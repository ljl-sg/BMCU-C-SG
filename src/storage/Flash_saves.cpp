// ============================================================================
// 文件：Flash_saves.cpp
// 职责：NVG 持久化
//   双页 NVM + 磨损均衡 · 耗材信息按槽位分页存储 · AMS 状态 · 标定值
// 主要接口：flash_saves_init / flash_background_run
//           flash_ams_state_write / ams_datas_read
// 依赖：WCH SDK（FLASH/CRC）、_bus_hardware（只在总线空闲时写）
// 注意：写 Flash 会阻塞，必须避免与总线通信抢时间；结构体字段变更要升版本号
// ============================================================================
#include "Flash_saves.h"
#include "hal/irq_wch.h"
#include "hal/time_hw.h"
#include <string.h>
#include "_bus_hardware.h"

#include "ch32v20x_rcc.h"
#include "ch32v20x_crc.h"
#include "ch32v20x_flash.h"

static_assert(sizeof(flash_filamentinfo) == 32u, "flash_filamentinfo must be 32 bytes");
static_assert(alignof(flash_filamentinfo) >= 4u, "flash_filamentinfo must be 4-byte aligned");

static uint32_t crc32_hw_words(const void* data, uint32_t bytes)
{
    const uint32_t* p = (const uint32_t*)data;
    CRC->CTLR = 1u;
    for (uint32_t i = 0u; i < (bytes >> 2); i++) CRC->DATAR = p[i];
    return CRC->DATAR;
}

static inline uint32_t ams_fil_page(uint8_t filament_idx)
{
    return FLASH_NVM_AMS_ADDR + (uint32_t)filament_idx * FLASH_NVM256_PAGE_SIZE;
}

static constexpr uint32_t FLASH_ERASED_WORD = 0xE339E339u;

class flash_clock_guard
{
    const uint32_t was_slow;
public:
    flash_clock_guard() : was_slow(time_hw_slow) {
        if (!was_slow) time_hw_flash_clock(1u);
    }
    ~flash_clock_guard() {
        if (!was_slow && !(FLASH->STATR & FLASH_FLAG_BSY)) time_hw_flash_clock(0u);
    }
};

static inline bool flash_word_is_blank(uint32_t v)
{
    return v == FLASH_ERASED_WORD || v == 0xFFFFFFFFu;
}

static bool flash_range_is_erased(uint32_t base_addr, uint32_t bytes)
{
    flash_clock_guard clock;
    const uint32_t* p = (const uint32_t*)base_addr;

    for (uint32_t i = 0u; i < (bytes >> 2); i++)
    {
        if (!flash_word_is_blank(p[i])) return false;
    }

    return true;
}

static constexpr uint32_t FLASH_ERASE_TIMEOUT_US = 32000u;
static constexpr uint32_t FLASH_PROGRAM_TIMEOUT_US = 4000u;
static bool g_flash_fault = false;

static bool flash_wait_ready(uint32_t timeout_us)
{
    const uint32_t started = time_ticks32();
    const uint32_t timeout = us_to_ticks32(timeout_us);
    while (FLASH->STATR & FLASH_FLAG_BSY)
        if ((uint32_t)(time_ticks32() - started) >= timeout) return false;
    return (FLASH->STATR & FLASH_FLAG_WRPRTERR) == 0u;
}

static bool flash256_erase(uint32_t page_addr)
{
    if (page_addr & (FLASH_NVM256_PAGE_SIZE - 1u)) return false;
    if (g_flash_fault || !flash_background_idle()) return false;
    flash_clock_guard clock;
    const uint32_t irq = irq_save_wch();
    FLASH_Unlock_Fast();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
    FLASH->CTLR |= 0x00020000u;
    FLASH->ADDR = page_addr;
    FLASH->CTLR |= 0x00000040u;
    const bool ok = flash_wait_ready(FLASH_ERASE_TIMEOUT_US);
    if (!(FLASH->STATR & FLASH_FLAG_BSY)) {
        FLASH->CTLR &= ~0x00020000u;
        FLASH_Lock_Fast();
        FLASH_Lock();
    }
    irq_restore_wch(irq);
    const bool verified = ok && flash_range_is_erased(page_addr, FLASH_NVM256_PAGE_SIZE);
    if (!verified) g_flash_fault = true;
    return verified;
}

static bool flash_word_prog_std(uint32_t addr, uint32_t data)
{
    if ((addr & 3u) || g_flash_fault || !flash_background_idle()) return false;
    flash_clock_guard clock;
    if (*(const volatile uint32_t*)addr == data) return true;
    const uint32_t irq = irq_save_wch();
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
    FLASH->CTLR |= 1u;
    *(volatile uint16_t*)addr = (uint16_t)data;
    bool ok = flash_wait_ready(FLASH_PROGRAM_TIMEOUT_US);
    if (ok) {
        *(volatile uint16_t*)(addr + 2u) = (uint16_t)(data >> 16);
        ok = flash_wait_ready(FLASH_PROGRAM_TIMEOUT_US);
    }
    if (!(FLASH->STATR & FLASH_FLAG_BSY)) {
        FLASH->CTLR &= ~1u;
        FLASH_Lock();
    }
    irq_restore_wch(irq);
    const bool verified = ok && *(const volatile uint32_t*)addr == data;
    if (!verified) g_flash_fault = true;
    return verified;
}

static bool flash_prog_words(uint32_t base_addr, const uint32_t* words, uint32_t count)
{
    if (base_addr & 3u) return false;

    for (uint32_t i = 0u; i < count; i++)
    {
        if (!flash_word_prog_std(base_addr + (i << 2), words[i]))
            return false;
    }

    return true;
}

static bool nvm256_write(uint32_t page_addr, uint32_t magic, uint16_t ver, uint32_t rsv,
                         const void* payload, uint16_t len)
{
    if (len > (uint16_t)(NVM256_CRC_OFF - sizeof(NVM256_HDR))) return false;
    if (g_flash_fault || !flash_background_idle()) return false;
    flash_clock_guard clock;

    alignas(4) uint32_t w[64];
    uint8_t* b = (uint8_t*)w;
    memset(b, 0xFF, FLASH_NVM256_PAGE_SIZE);

    NVM256_HDR h{};
    h.magic = magic;
    h.ver = ver;
    h.len = len;
    h.rsv = rsv;

    memcpy(b, &h, sizeof(h));
    if (len) memcpy(b + sizeof(h), payload, len);

    const uint32_t crc = crc32_hw_words(b, NVM256_CRC_OFF);
    memcpy(b + NVM256_CRC_OFF, &crc, 4u);

    if (!flash256_erase(page_addr)) return false;
    if (!flash_prog_words(page_addr + 4u, w + 1u, 63u)) return false;
    return flash_word_prog_std(page_addr, w[0]);
}

static bool nvm256_read(uint32_t page_addr, uint32_t magic, uint16_t ver,
                        void* out, uint16_t max_len, uint16_t* got_len, uint32_t* rsv_out)
{
    if (FLASH->STATR & FLASH_FLAG_BSY) return false;
    flash_clock_guard clock;
    const uint8_t* b = (const uint8_t*)page_addr;

    const uint32_t stored = *(const uint32_t*)(b + NVM256_CRC_OFF);
    if (flash_word_is_blank(stored)) return false;

    const uint32_t crc = crc32_hw_words(b, NVM256_CRC_OFF);
    if (crc != stored) return false;

    NVM256_HDR h{};
    memcpy(&h, b, sizeof(h));

    if (h.magic != magic) return false;
    if (h.ver != ver) return false;
    if (h.len > max_len) return false;

    if (h.len) memcpy(out, b + sizeof(h), h.len);
    if (got_len) *got_len = h.len;
    if (rsv_out) *rsv_out = h.rsv;
    return true;
}

static constexpr uint32_t FIL_SLOT_WORDS = 10u;
static constexpr uint32_t FIL_SLOT_BYTES = FIL_SLOT_WORDS * 4u;
static constexpr uint32_t FIL_SLOTS_PER_PAGE = 6u;
static constexpr uint32_t FIL_SCRATCH_ADDR = FLASH_NVM_BASE_ADDR + 14u * FLASH_NVM256_PAGE_SIZE;
static constexpr uint32_t FIL_SCRATCH_MAGIC = 0x32524340u;

static_assert(FIL_SLOT_BYTES * FIL_SLOTS_PER_PAGE <= FLASH_NVM256_PAGE_SIZE, "FIL journal too large");

static inline uint32_t fil_page_addr(uint8_t filament_idx)
{
    return ams_fil_page(filament_idx);
}

static inline void fil_slot_pack(uint32_t w[FIL_SLOT_WORDS], const flash_filamentinfo* info)
{
    w[0] = MAGIC_FIL;
    memcpy(&w[1], info, sizeof(*info));
    w[FIL_SLOT_WORDS - 1u] = crc32_hw_words(w, (FIL_SLOT_WORDS - 1u) * 4u);
}

static inline bool fil_slot_valid(const uint32_t* p, flash_filamentinfo* out)
{
    if (p[0] != MAGIC_FIL) return false;
    if (crc32_hw_words(p, (FIL_SLOT_WORDS - 1u) * 4u) != p[FIL_SLOT_WORDS - 1u]) return false;
    if (out) memcpy(out, &p[1], sizeof(*out));
    return true;
}

static bool fil_scan_page(uint32_t base, flash_filamentinfo* last, uint32_t* first_empty)
{
    flash_clock_guard clock;
    bool found = false;

    if (first_empty) *first_empty = FIL_SLOTS_PER_PAGE;

    for (uint32_t s = 0u; s < FIL_SLOTS_PER_PAGE; s++)
    {
        const uint32_t* p = (const uint32_t*)(base + s * FIL_SLOT_BYTES);

        bool blank = true;
        for (uint32_t i = 0u; i < FIL_SLOT_WORDS; i++)
            if (!flash_word_is_blank(p[i])) { blank = false; break; }
        if (blank)
        {
            if (first_empty && *first_empty == FIL_SLOTS_PER_PAGE)
                *first_empty = s;
            continue;
        }

        if (first_empty) *first_empty = FIL_SLOTS_PER_PAGE;
        flash_filamentinfo tmp;
        if (fil_slot_valid(p, &tmp))
        {
            if (last) *last = tmp;
            found = true;
        }
    }

    return found;
}

static uint8_t g_fil_have[4] = {0u, 0u, 0u, 0u};
static uint8_t g_fil_first_empty[4] = {0u, 0u, 0u, 0u};
static flash_filamentinfo g_fil_last[4];

static void fil_cache_load_one(uint8_t filament_idx)
{
    flash_filamentinfo last;
    uint32_t first_empty = FIL_SLOTS_PER_PAGE;
    const uint32_t base = fil_page_addr(filament_idx);

    if (fil_scan_page(base, &last, &first_empty))
    {
        g_fil_have[filament_idx] = 1u;
        g_fil_first_empty[filament_idx] = (uint8_t)first_empty;
        memcpy(&g_fil_last[filament_idx], &last, sizeof(last));
        return;
    }

    g_fil_have[filament_idx] = 0u;
    g_fil_first_empty[filament_idx] = (uint8_t)first_empty;
    memset(&g_fil_last[filament_idx], 0, sizeof(g_fil_last[filament_idx]));
}

static constexpr uint32_t STA_TAG = 0xA6u;
static constexpr uint32_t STA_PAGE_FIRST = 6u;
static constexpr uint32_t STA_PAGE_COUNT = 7u;   // 腾出第 8 页（page 13）给运行时配置
static constexpr uint32_t STA_SLOT_BYTES = 8u;
static constexpr uint32_t STA_SLOTS_PER_PAGE = (FLASH_NVM256_PAGE_SIZE / STA_SLOT_BYTES);
static constexpr uint32_t STA_TOTAL_SLOTS = (STA_PAGE_COUNT * STA_SLOTS_PER_PAGE);
static constexpr uint32_t CAL_BACKUP_ADDR = FLASH_NVM_BASE_ADDR + 15u * FLASH_NVM256_PAGE_SIZE;

static uint16_t g_sta_seq = 0u;
static uint16_t g_sta_slot = 0u;
static uint16_t g_sta_saved_slot = 0u;
static uint8_t g_sta_have_saved = 0u;
static uint8_t g_sta_saved_loaded = 0xFFu;
static bool g_sta_scanned = false;

static void flash_runtime_cache_clear(void)
{
    memset(g_fil_have, 0, sizeof(g_fil_have));
    memset(g_fil_first_empty, 0, sizeof(g_fil_first_empty));
    memset(g_fil_last, 0, sizeof(g_fil_last));

    g_sta_seq = 0u;
    g_sta_slot = 0u;
    g_sta_saved_slot = 0u;
    g_sta_have_saved = 0u;
    g_sta_saved_loaded = 0xFFu;
    g_sta_scanned = false;
}

bool flash_nvm_full_clear(void)
{
    if (!flash_background_idle()) return false;
    flash_clock_guard clock;
    for (uint32_t i = 0u; i < FLASH_NVM_PAGE_COUNT; i++)
        if (!flash256_erase(FLASH_NVM_BASE_ADDR + i * FLASH_NVM256_PAGE_SIZE)) return false;

    flash_runtime_cache_clear();
    return true;
}

static inline uint32_t sta_page_addr(uint32_t page_i)
{
    return FLASH_NVM_BASE_ADDR + (STA_PAGE_FIRST + page_i) * FLASH_NVM256_PAGE_SIZE;
}

static inline uint32_t sta_slot_addr(uint32_t slot)
{
    const uint32_t page_i = slot / STA_SLOTS_PER_PAGE;
    const uint32_t slot_i = slot - page_i * STA_SLOTS_PER_PAGE;
    return sta_page_addr(page_i) + slot_i * STA_SLOT_BYTES;
}

struct flash_job
{
    uint32_t words[FIL_SLOT_WORDS];
    uint32_t addr;
    uint32_t started;
    uint16_t slot;
    uint8_t kind;
    uint8_t channel;
    uint8_t halfwords;
    uint8_t index;
    uint8_t phase;
    bool erase;
    bool rollover;
};

static flash_job g_flash_job = {};

static uint8_t flash_job_halfword(const flash_job& job)
{
    const uint8_t index = job.index + 2u;
    return index < job.halfwords ? index : index - job.halfwords;
}

bool flash_background_idle(void)
{
    return !g_flash_job.kind && !(FLASH->STATR & FLASH_FLAG_BSY);
}

void flash_background_run(void)
{
    flash_job &job = g_flash_job;
    if (!job.kind) {
        if (time_hw_slow && !(FLASH->STATR & FLASH_FLAG_BSY)) {
            FLASH->CTLR &= ~(0x00020000u | 1u);
            FLASH_Lock_Fast();
            FLASH_Lock();
            time_hw_flash_clock(0u);
        }
        return;
    }
    if (job.phase) {
        if (FLASH->STATR & FLASH_FLAG_BSY) {
            const uint32_t timeout = job.phase == 1u ? FLASH_ERASE_TIMEOUT_US : FLASH_PROGRAM_TIMEOUT_US;
            if ((uint32_t)(time_ticks32() - job.started) >= us_to_ticks32(timeout)) g_flash_fault = true;
            return;
        }
        FLASH->CTLR &= ~(0x00020000u | 1u);
        FLASH_Lock_Fast();
        FLASH_Lock();
        bool ok = !g_flash_fault && !(FLASH->STATR & FLASH_FLAG_WRPRTERR);
        if (job.phase == 1u) {
            ok = ok && flash_range_is_erased(job.addr & ~(FLASH_NVM256_PAGE_SIZE - 1u), FLASH_NVM256_PAGE_SIZE);
            job.erase = false;
        } else {
            const uint8_t index = flash_job_halfword(job);
            const uint16_t expected = (uint16_t)(job.words[index >> 1] >> ((index & 1u) * 16u));
            ok = ok && *(const volatile uint16_t*)(job.addr + (uint32_t)index * 2u) == expected;
            ++job.index;
        }
        job.phase = 0u;
        time_hw_flash_clock(0u);
        if (!ok) {
            g_flash_fault = true;
            job.kind = 0u;
            return;
        }
        if (job.index == job.halfwords) {
            if (job.kind == 3u) {
                job.kind = 1u;
                job.addr = fil_page_addr(job.channel);
                job.words[0] = MAGIC_FIL;
                job.words[FIL_SLOT_WORDS - 1u] = crc32_hw_words(job.words, (FIL_SLOT_WORDS - 1u) * 4u);
                job.index = 0u;
                job.erase = true;
                return;
            }
            if (job.kind == 1u && job.rollover) {
                job.kind = 4u;
                job.addr = FIL_SCRATCH_ADDR;
                job.index = job.halfwords = 0u;
                job.erase = true;
                return;
            }
            if (job.kind == 1u || job.kind == 4u) {
                memcpy(&g_fil_last[job.channel], &job.words[1], sizeof(flash_filamentinfo));
                g_fil_have[job.channel] = 1u;
            } else {
                g_sta_seq = (uint16_t)(g_sta_seq + 1u);
                g_sta_saved_slot = job.slot;
                g_sta_saved_loaded = job.channel;
                g_sta_have_saved = 1u;
            }
            job.kind = 0u;
            return;
        }
    }
    if (g_flash_fault || !bus_background_ready()) return;
    const uint32_t irq = irq_save_wch();
    time_hw_flash_clock(1u);
    job.started = time_ticks32();
    if (job.erase) {
        FLASH_Unlock_Fast();
        FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
        FLASH->CTLR |= 0x00020000u;
        FLASH->ADDR = job.addr & ~(FLASH_NVM256_PAGE_SIZE - 1u);
        job.phase = 1u;
        FLASH->CTLR |= 0x00000040u;
    } else {
        const uint8_t index = flash_job_halfword(job);
        FLASH_Unlock();
        FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPRTERR);
        FLASH->CTLR |= 1u;
        job.phase = 2u;
        *(volatile uint16_t*)(job.addr + (uint32_t)index * 2u) =
            (uint16_t)(job.words[index >> 1] >> ((index & 1u) * 16u));
    }
    irq_restore_wch(irq);
}

static bool fil_scratch_recover(void)
{
    if (g_flash_fault || !flash_background_idle()) return false;
    flash_clock_guard clock;
    const uint32_t* saved = (const uint32_t*)FIL_SCRATCH_ADDR;
    if ((saved[0] & ~3u) != FIL_SCRATCH_MAGIC ||
        crc32_hw_words(saved, (FIL_SLOT_WORDS - 1u) * 4u) != saved[FIL_SLOT_WORDS - 1u])
        return true;
    const uint8_t channel = saved[0] & 3u;
    flash_filamentinfo info;
    memcpy(&info, &saved[1], sizeof(info));
    const bool restored = g_fil_have[channel] && memcmp(&g_fil_last[channel], &info, sizeof(info)) == 0;
    g_fil_last[channel] = info;
    g_fil_have[channel] = 1u;
    if (!restored) {
        uint32_t words[FIL_SLOT_WORDS];
        fil_slot_pack(words, &info);
        const uint32_t addr = fil_page_addr(channel);
        if (!flash256_erase(addr) || !flash_prog_words(addr + 4u, words + 1u, FIL_SLOT_WORDS - 1u) ||
            !flash_word_prog_std(addr, words[0])) return false;
        g_fil_first_empty[channel] = 1u;
    }
    return flash256_erase(FIL_SCRATCH_ADDR);
}

void flash_saves_init(void)
{
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);

    flash_runtime_cache_clear();
    g_flash_job = {};
    g_flash_fault = false;
    flash_clock_guard clock;
    FLASH_Unlock();
    FLASH_Unlock_Fast();
    FLASH_Access_Clock_Cfg(FLASH_Access_SYSTEM_HALF);
    FLASH_Lock_Fast();
    FLASH_Lock();

    for (uint8_t i = 0u; i < 4u; i++)
        fil_cache_load_one(i);
    uint8_t loaded;
    if (!flash_ams_state_read(&loaded)) g_flash_fault = true;
    if (!fil_scratch_recover()) g_flash_fault = true;
}

bool flash_ams_filament_write(uint8_t filament_idx, const flash_filamentinfo* info)
{
    if (!info || filament_idx >= 4u) return false;
    if (g_flash_fault || !flash_background_idle()) return false;

    if (g_fil_have[filament_idx] &&
        memcmp(&g_fil_last[filament_idx], info, sizeof(*info)) == 0)
        return true;

    uint32_t slot = g_fil_first_empty[filament_idx];
    const bool erase = slot >= FIL_SLOTS_PER_PAGE;
    if (erase) slot = 0u;
    flash_job &job = g_flash_job;
    job = {};
    job.kind = erase ? 3u : 1u;
    job.channel = filament_idx;
    job.addr = erase ? FIL_SCRATCH_ADDR : fil_page_addr(filament_idx) + slot * FIL_SLOT_BYTES;
    job.erase = erase;
    job.rollover = erase;
    job.halfwords = FIL_SLOT_WORDS * 2u;
    fil_slot_pack(job.words, info);
    if (erase) {
        job.words[0] = FIL_SCRATCH_MAGIC | filament_idx;
        job.words[FIL_SLOT_WORDS - 1u] = crc32_hw_words(job.words, (FIL_SLOT_WORDS - 1u) * 4u);
    }
    g_fil_first_empty[filament_idx] = (uint8_t)(slot + 1u);
    return false;
}

bool flash_ams_filament_read(uint8_t filament_idx, flash_filamentinfo* out)
{
    if (!out || filament_idx >= 4u) return false;
    if (!g_fil_have[filament_idx]) return false;

    memcpy(out, &g_fil_last[filament_idx], sizeof(*out));
    return true;
}

bool flash_ams_filament_clear(uint8_t filament_idx)
{
    if (filament_idx >= 4u) return false;
    if (!flash256_erase(fil_page_addr(filament_idx))) return false;

    g_fil_have[filament_idx] = 0u;
    g_fil_first_empty[filament_idx] = 0u;
    memset(&g_fil_last[filament_idx], 0, sizeof(g_fil_last[filament_idx]));
    return true;
}

static uint32_t sta_find_slot(bool* erase)
{
    uint32_t slot = g_sta_slot;
    uint32_t scanned = 0u;
    for (; scanned < STA_TOTAL_SLOTS; scanned++) {
        if (flash_range_is_erased(sta_slot_addr(slot), STA_SLOT_BYTES)) break;
        slot = (slot + 1u) % STA_TOTAL_SLOTS;
    }
    *erase = scanned == STA_TOTAL_SLOTS;
    if (*erase) {
        uint32_t page = g_sta_slot / STA_SLOTS_PER_PAGE;
        if (g_sta_have_saved && page == g_sta_saved_slot / STA_SLOTS_PER_PAGE)
            page = (page + 1u) % STA_PAGE_COUNT;
        slot = page * STA_SLOTS_PER_PAGE;
    }
    return slot;
}

bool flash_ams_state_read(uint8_t* loaded_ch)
{
    if (!loaded_ch) return false;
    if (g_sta_scanned) {
        *loaded_ch = g_sta_saved_loaded;
        return true;
    }
    if (g_flash_fault || !flash_background_idle()) return false;
    flash_clock_guard clock;
    uint8_t best_ch = 0xFFu;
    uint16_t best_seq = 0u;
    uint32_t best_slot = 0u;
    bool have = false;

    for (uint32_t slot = 0u; slot < STA_TOTAL_SLOTS; slot++) {
        const uint32_t a = sta_slot_addr(slot);
        const uint32_t w0 = *(const volatile uint32_t*)(a + 0u);
        const uint32_t w1 = *(const volatile uint32_t*)(a + 4u);
        if ((w0 >> 24) != STA_TAG) continue;
        if ((w0 ^ w1) != MAGIC_STA) continue;
        const uint16_t seq = (uint16_t)((w0 >> 8) & 0xFFFFu);
        const uint8_t ch = (uint8_t)(w0 & 0xFFu);
        if (ch >= 4u && ch != 0xFFu) continue;
        if (!have || (int16_t)(seq - best_seq) > 0) {
            have = true;
            best_seq = seq;
            best_ch = ch;
            best_slot = slot;
        }
    }

    g_sta_seq = have ? (uint16_t)(best_seq + 1u) : 0u;
    g_sta_saved_slot = (uint16_t)best_slot;
    g_sta_slot = have ? (uint16_t)((best_slot + 1u) % STA_TOTAL_SLOTS) : 0u;
    g_sta_have_saved = have;
    g_sta_saved_loaded = best_ch;
    g_sta_scanned = true;
    *loaded_ch = best_ch;
    return true;
}

bool flash_ams_state_write(uint8_t loaded_ch)
{
    if (loaded_ch >= 4u && loaded_ch != 0xFFu) return false;
    if (g_flash_fault || !flash_background_idle()) return false;
    if (g_sta_have_saved && g_sta_saved_loaded == loaded_ch) return true;
    if (!bus_background_ready()) return false;
    flash_clock_guard clock;
    bool erase;
    const uint32_t slot = sta_find_slot(&erase);
    flash_job &job = g_flash_job;
    job = {};
    job.kind = 2u;
    job.channel = loaded_ch;
    job.slot = (uint16_t)slot;
    job.addr = sta_slot_addr(slot);
    job.erase = erase;
    job.halfwords = 4u;
    job.words[0] = (STA_TAG << 24) | ((uint32_t)g_sta_seq << 8) | loaded_ch;
    job.words[1] = job.words[0] ^ MAGIC_STA;
    g_sta_slot = (uint16_t)((slot + 1u) % STA_TOTAL_SLOTS);
    return false;
}

struct alignas(4) flash_cal_payload
{
    float offs[4];
    float vmin[4];
    float vmax[4];
    float dm_none[4];
};

static bool cal_latest(flash_cal_payload* out, uint32_t* rsv, uint32_t* addr)
{
    bool have = false;
    for (uint8_t i = 0u; i < 2u; i++) {
        const uint32_t page = i ? CAL_BACKUP_ADDR : FLASH_NVM_CAL_ADDR;
        flash_cal_payload p;
        uint16_t got = 0u;
        uint32_t candidate = 0u;
        if (!nvm256_read(page, MAGIC_CAL, 2u, &p, sizeof(p), &got, &candidate) || got != sizeof(p)) continue;
        if (!have || (int16_t)((uint16_t)(candidate >> 16) - (uint16_t)(*rsv >> 16)) > 0) {
            if (out) *out = p;
            *rsv = candidate;
            *addr = page;
            have = true;
        }
    }
    return have;
}

static bool cal_commit(const flash_cal_payload& p, uint32_t flags)
{
    if (g_flash_fault || !flash_background_idle()) return false;
    uint32_t rsv = 0u, addr = CAL_BACKUP_ADDR;
    const bool have = cal_latest(nullptr, &rsv, &addr);
    const uint16_t seq = have ? (uint16_t)((rsv >> 16) + 1u) : 0u;
    return nvm256_write(addr == FLASH_NVM_CAL_ADDR ? CAL_BACKUP_ADDR : FLASH_NVM_CAL_ADDR,
        MAGIC_CAL, 2u, ((uint32_t)seq << 16) | flags, &p, sizeof(p));
}

bool flash_mc_pull_cal_write_all(const float offs[4], const float vmin[4], const float vmax[4], const int8_t pol[4], const float dm_none[4], uint8_t valid_mask)
{
    flash_cal_payload p;
    memcpy(p.offs, offs, sizeof(p.offs));
    memcpy(p.vmin, vmin, sizeof(p.vmin));
    memcpy(p.vmax, vmax, sizeof(p.vmax));
    memcpy(p.dm_none, dm_none, sizeof(p.dm_none));

    uint32_t rsv = (uint32_t)(valid_mask & 0x0Fu) << 8;
    for (uint8_t ch = 0u; ch < 4u; ch++)
    {
        if (pol && pol[ch] < 0) rsv |= (1u << ch);
    }

    return cal_commit(p, rsv);
}

bool flash_mc_pull_cal_read(float offs[4], float vmin[4], float vmax[4], int8_t pol[4], float dm_none[4], uint8_t* valid_mask)
{
    flash_cal_payload p;
    uint32_t rsv = 0u, addr = 0u;
    if (!cal_latest(&p, &rsv, &addr)) return false;
    if (valid_mask) *valid_mask = (uint8_t)((rsv >> 8) & 0x0Fu);

    memcpy(offs, p.offs, sizeof(p.offs));
    memcpy(vmin, p.vmin, sizeof(p.vmin));
    memcpy(vmax, p.vmax, sizeof(p.vmax));
    memcpy(dm_none, p.dm_none, sizeof(p.dm_none));

    if (pol)
    {
        for (uint8_t ch = 0u; ch < 4u; ch++)
            pol[ch] = (rsv & (1u << ch)) ? -1 : 1;
    }

    return true;
}

bool flash_mc_pull_cal_clear(void)
{
    const flash_cal_payload p = {};
    return cal_commit(p, 0u);
}

bool flash_motion_write(const void* in, uint16_t bytes)
{
    if (!in || bytes == 0u) return false;
    return nvm256_write(FLASH_NVM_MOTION_ADDR, MAGIC_MOT, VER_1, 0u, in, bytes);
}

bool flash_motion_read(void* out, uint16_t bytes)
{
    if (!out || bytes == 0u) return false;

    uint16_t got = 0u;
    if (!nvm256_read(FLASH_NVM_MOTION_ADDR, MAGIC_MOT, VER_1,
                     out, bytes, &got, nullptr))
        return false;

    return (got != 0u) && (got <= bytes);
}

bool flash_motion_clear(void)
{
    return flash256_erase(FLASH_NVM_MOTION_ADDR);
}

// ===== 运行时配置（CFG）：独立一页，格式与 MOT 一致 =====
static constexpr uint32_t MAGIC_CFG = 0x43464731u; // 'CFG1'

bool flash_cfg_write(const void* in, uint16_t bytes)
{
    if (!in || bytes == 0u) return false;
    return nvm256_write(FLASH_CFG_ADDR, MAGIC_CFG, VER_1, 0u, in, bytes);
}

bool flash_cfg_read(void* out, uint16_t bytes)
{
    if (!out || bytes == 0u) return false;
    uint16_t got = 0u;
    if (!nvm256_read(FLASH_CFG_ADDR, MAGIC_CFG, VER_1, out, bytes, &got, nullptr))
        return false;
    return (got != 0u) && (got <= bytes);
}

bool flash_cfg_clear(void)
{
    return flash256_erase(FLASH_CFG_ADDR);
}
