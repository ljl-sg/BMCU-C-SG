// ============================================================================
// 文件：bambu_bus_ams.cpp
// 职责：BambuBus 协议核心（P/A 系列打印机）
//   帧解析（长帧/短帧 + CRC）· 命令分发 · 在线检测与注册握手
//   耗材信息读写 · 版本号 · 序列号应答 · 静默指令入口（0x04A0）
// 主要接口：bambubus_init / bambubus_run / bambubus_ams_num
//           bambubus_registered / get_packet_type
// 依赖：_bus_hardware（收发）、crc_bus（校验）、seq_no（序列号）、
//       vendor_mute（静默状态机）、ams_addressing（槽位宏）
// 注意：注册路径（online_detect）是打印机能否识别本机的关键，改动需硬件验证
// ============================================================================
#include "bambu_bus_ams.h"
#include "seq_no.h"
#include "vendor_mute.h"

#include <string.h>
#include "hal/irq_wch.h"
#include "ams.h"
#include "hal/time_hw.h"
#include "app_api.h"
#include "_bus_hardware.h"
#include "crc_bus.h"
#include "ams_addressing.h"
#include "runtime_cfg.h"
#include "Motion_control.h"

// ===================== BambuBus 协议常量 =====================
// 命令字
static constexpr uint16_t CMD_MC_ONLINE     = 0x021A;  // 在线检测（注册靠它）
static constexpr uint16_t CMD_READ_FILAMENT = 0x0211;  // 读耗材信息
static constexpr uint16_t CMD_SET_FILAMENT2 = 0x0218;  // 写耗材信息（type2）
static constexpr uint16_t CMD_VERSION       = 0x0103;  // 版本号
static constexpr uint16_t CMD_SERIAL_NUMBER = 0x0402;  // 序列号（15 位 ASCII + 显示字段）
static constexpr uint16_t CMD_VENDOR_MUTE   = 0x04A0;  // 哨兵下发的静默复位指令
static constexpr uint16_t CMD_DIAG_REQ      = 0x04A1;  // 诊断请求（哨兵 → BMCU）
static constexpr uint16_t CMD_DIAG_RSP      = 0x04A2;  // 诊断应答（BMCU → 哨兵）
static constexpr uint16_t CMD_CFG_WRITE     = 0x04A3;  // 写运行时配置（哨兵 → BMCU）
static constexpr uint16_t CMD_CFG_RSP       = 0x04A4;  // 配置应答（BMCU → 哨兵）

// 地址
static constexpr uint16_t AMS_ADDR_STRIDE   = 0x0801;  // 每个 AMS 槽位的总线地址步长

// 序列号
static constexpr uint8_t  SERIAL_LEN        = 15;      // ASCII 序列号字符数
static constexpr uint8_t  SERIAL_CFG_LEN    = 6;       // 配置段字符数（5 字段 + 分隔符）
static constexpr uint8_t  SERIAL_UID_LEN    = 9;       // UID 段字符数
static constexpr uint8_t  SERIAL_DISP_OFF   = 33;      // 显示字段在报文中的偏移
static constexpr uint8_t  SERIAL_DISP_LEN   = 8;       // 显示字段字节数（8 字节 = 16 nibble）

// 芯片 UID
static constexpr uint32_t MCU_UID_ADDR      = 0x1FFFF7E8u;
static constexpr uint8_t  MCU_UID_BYTES     = 12;      // CH32V203 唯一 ID 96 位

// 静默指令参数
static constexpr uint16_t MUTE_DEFAULT_MS   = 30000;   // 未指定时的默认静默时长
static constexpr uint16_t MUTE_MIN_MS       = 1000;    // 允许的最小值
static constexpr uint16_t MUTE_MAX_MS       = 60000;   // 允许的最大值
// ============================================================

static_assert(BAMBU_BUS_AMS_NUM >= 0 && BAMBU_BUS_AMS_NUM <= 4, "invalid AMS index");

// ============ 变体标识（用于序列号）============
// 进料力度：0 = soft_load，1 = standard，2 = high_force_load

// 退料长度：0 = 0.20f，1 = 0.50f，2 = 0.70f，3 = 0.90f
// 注意：浮点常量不能在 #if 里比较，这里交给编译器做常量折叠

static void bambubus_build_static_serial(void);
// 64-bit ticks：32 位差值在 2^31 tick（18MHz 下约 119 秒）后翻符号，
// 打印机长时间静默时会从「报错」翻成「正常」（上游 PR #167）
static uint64_t bambubus_heartbeat_deadline = 0u;

#if BMCU_AMS_AUTO
static uint8_t auto_ams_num = 0u;
static bool auto_arrange_wait = false;
#endif

uint8_t bambubus_ams_num(void)
{
#if BMCU_AMS_AUTO
    return auto_ams_num;
#else
    return (uint8_t)BAMBU_BUS_AMS_NUM;
#endif
}

uint8_t bambubus_local_ams_index(void)
{
    return (uint8_t)BMCU_LOCAL_AMS_INDEX;
}

void bambubus_heartbeat_seen_fast(void)
{
    bambubus_heartbeat_deadline = time_ticks64() + ms_to_ticks32(1000u);
}

bool package_check_crc16(uint8_t *data, int data_length)
{
    if (!data || data_length < 7 || data_length > 1280) return false;

    const int crc_off = data_length - 2;
    const uint16_t num = bus_crc16(data, (uint32_t)crc_off);

    return (data[crc_off] == (num & 0xFFu)) &&
           (data[crc_off + 1] == ((num >> 8) & 0xFFu));
}

void bambubus_init()
{
#if BMCU_AMS_AUTO
    auto_ams_num = 0u;
    auto_arrange_wait = false;
#endif
    bambubus_build_static_serial();

}

void package_add_crc(uint8_t *data, int send_data_length) // 为数据包添加crc校验
{
    if (!data || send_data_length < 7 || send_data_length > 1280) return;
    if (!(data[1] & 0x80) && send_data_length < 15) return;
    if (data[1] & 0x80) // 获取数据包头位置
    {

        data[3] = bus_crc8(data, 3); // 短帧头校验
    }
    else
    {
        data[6] = bus_crc8(data, 6); // 长帧头校验
    }
    send_data_length -= 2;                                              // 校验位之前的数据长度
    uint16_t num = bus_crc16(data, (uint32_t)send_data_length); // 计算crc16校验
    data[(send_data_length)] = num & 0xFF;                              // crc16校验低字节
    data[(send_data_length + 1)] = num >> 8;                            // crc16校验高字节
}

struct bambubus_long_packet_data
{
    uint16_t package_number;
    uint16_t package_length;
    uint8_t crc8;
    uint16_t target_address;
    uint16_t source_address;
    uint16_t type;
    uint8_t *datas;
    uint16_t data_length;
} __attribute__((packed));

void bambubus_long_package_get(bambubus_long_packet_data *data)
{
    if (!data || data->data_length > 1265u || (data->data_length && !data->datas)) return;
    if (bus_port_to_host.send_data_len != 0) return;
    uint8_t* out = bus_port_to_host.tx_build_buf();

    out[0] = 0x3D;
    out[1] = 0x00;

    data->package_length = data->data_length + 15;
    memcpy(out + 2,  data,        11);
    memcpy(out + 13, data->datas, data->data_length);

    package_add_crc(out, data->data_length + 15);
    bus_port_to_host.send_data_len = data->data_length + 15;
}

void bambubus_long_package_analysis(uint8_t *buf, int data_length, bambubus_long_packet_data *data)
{
    if (data_length < 15) {
        memset(data, 0, sizeof(*data));
        return;
    }
    memcpy(data, buf + 2, 11);
    data->datas = buf + 13;
    data->data_length = data_length - 15; // +2byte CRC16
}

bambubus_long_packet_data printer_data_long;
// ==================== 供应商指令：总线哨兵控制静默 ====================
// 总线哨兵发 cmd=0x04A0，payload 为静默毫秒数（小端 2 字节）。
// BMCU 先回 ACK，200ms 后开始静默，静默结束后重置注册状态。
static uint8_t  s_vmute_ack[4];

void get_package_vendor_mute(uint8_t *buf, int length)
{
    (void)buf;
    (void)length;

    uint16_t ms = MUTE_DEFAULT_MS;
    if (printer_data_long.data_length >= 2)
        ms = (uint16_t)((uint16_t)printer_data_long.datas[0] |
                        ((uint16_t)printer_data_long.datas[1] << 8));

    // 收到的目标槽位（诊断用）
    const uint8_t recv_slot = (printer_data_long.data_length >= 3)
                              ? printer_data_long.datas[2] : 0xFFu;

    if (ms < MUTE_MIN_MS)  ms = MUTE_MIN_MS;
    if (ms > MUTE_MAX_MS)  ms = MUTE_MAX_MS;

    // 无条件回 ACK，载荷 = [ms_lo, ms_hi, 我的槽位, 收到的槽位]
    // 这样抓包里能直接看出：BMCU 是否收到、它认为自己是几号槽、收到的是几号槽
    s_vmute_ack[0] = (uint8_t)(ms & 0xFFu);
    s_vmute_ack[1] = (uint8_t)(ms >> 8);
    s_vmute_ack[2] = bambubus_ams_num();
    s_vmute_ack[3] = recv_slot;

    bambubus_long_packet_data data;
    data.datas = s_vmute_ack;
    data.data_length = 4u;
    data.package_number = (uint16_t)(printer_data_long.package_number & 0xFF00u);
    data.type = 0x04A0;
    data.source_address = printer_data_long.target_address;
    data.target_address = printer_data_long.source_address;
    bambubus_long_package_get(&data);

    // 槽位不匹配：只回 ACK，不静默
    if (printer_data_long.data_length >= 3 && recv_slot != bambubus_ams_num())
        return;

    vendor_mute_arm(ms);
}

// ==================== 供应商指令：诊断查询（0x04A1 / 0x04A2）====================
// 哨兵发 0x04A1，payload = [slot, item]；BMCU 回 0x04A2（item=0 20 B / item=1 42 B）。
// 只回本槽位；静默窗口内不回包（哨兵超时后显示「静默中」，见规格 4.9）。
// 组包走 bambubus_long_package_get，复用现有 CRC8/CRC16 与发送路径。
static uint8_t s_diag_rsp[BM_DIAG_CH_LEN];

static inline void diag_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint8_t diag_build_sys(uint8_t *out)
{
    bm_diag_sys_t s;
    bm_diag_sys_get(&s);

    out[0]  = s.ver;
    out[1]  = s.slot;
    out[2]  = s.sys_flags;
    out[3]  = s.reset_cause;
    diag_put_u16(out + 4,  (uint16_t)(s.uptime_s & 0xFFFFu));
    diag_put_u16(out + 6,  (uint16_t)(s.uptime_s >> 16));
    diag_put_u16(out + 8,  s.reg_count);
    diag_put_u16(out + 10, s.last_reg_s);
    out[12] = s.fw_major;
    out[13] = s.fw_year;
    out[14] = s.fw_week;
    out[15] = s.fw_build;
    diag_put_u16(out + 16, s.loop_us_max);
    out[18] = s.loop_us_100us;
    out[19] = s.variant;                       // 固件变体位
    for (uint8_t i = 0; i < 15u; ++i)          // v2：15 位序列号
        out[20u + i] = (uint8_t)s.serial[i];
    out[35] = 0u;                              // 保留

    return BM_DIAG_SYS_LEN;
}

static uint8_t diag_build_channels(uint8_t *out)
{
    out[0] = BM_DIAG_VER;
    out[1] = bambubus_ams_num();

    for (uint8_t ch = 0; ch < 4u; ++ch)
    {
        bm_diag_ch_t c;
        uint8_t *p = out + 2u + (uint16_t)ch * 10u;

        if (!bm_diag_channel_get(ch, &c))
        {
            memset(p, 0, 10u);
            continue;
        }

        diag_put_u16(p + 0, c.pressure_x100);
        diag_put_u16(p + 2, c.buf_mv);
        diag_put_u16(p + 4, c.key_mv);
        p[6] = c.key_state;
        diag_put_u16(p + 7, c.angle_x10);
        p[9] = c.ch_flags;
    }

    return BM_DIAG_CH_LEN;
}

static void get_package_diag_request(uint8_t *buf, int length)
{
    (void)buf;
    (void)length;

    if (printer_data_long.data_length < 2u) return;

    // 静默窗口内不回包：必定失败，让哨兵直接显示「静默中」
    if (vendor_mute_pending()) return;

    const uint8_t slot = printer_data_long.datas[0];
    const uint8_t item = printer_data_long.datas[1];

    if (slot != bambubus_ams_num()) return;    // 问的不是本槽位

    uint8_t len;
    if (item == BM_DIAG_ITEM_SYS)          len = diag_build_sys(s_diag_rsp);
    else if (item == BM_DIAG_ITEM_CH)      len = diag_build_channels(s_diag_rsp);
    else return;                               // 未知 item：不应答，别占总线

    bambubus_long_packet_data data;
    data.datas = s_diag_rsp;
    data.data_length = len;
    data.package_number = printer_data_long.package_number;
    data.type = CMD_DIAG_RSP;
    data.source_address = printer_data_long.target_address;   // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;
    bambubus_long_package_get(&data);
}

// ==================== 供应商指令：写运行时配置（0x04A3 / 0x04A4）====================
// 哨兵发 0x04A3，payload = [slot, item, value, persist]
//   slot    目标槽位（必须等于本槽）
//   item    1 = 退料长度
//   value   退料长度（单位 0.01mm）：20 / 50 / 70 / 90
//   persist 1 = 写 Flash（掉电保持），0 = 仅本次运行生效
// BMCU 回 0x04A4，payload = [status, item, value, source]
//   status 0=ok 1=槽位不符 2=参数非法 3=Flash 写失败
//   source 0=编译期默认 1=Flash 配置
// 静默窗口内不回包（与诊断一致），哨兵会显示「静默中」。
static uint8_t s_cfg_rsp[4];

void get_package_cfg_write(uint8_t *buf, int length)
{
    (void)buf;
    (void)length;

    if (printer_data_long.data_length < 2u) return;
    if (vendor_mute_pending()) return;

    const uint8_t slot    = printer_data_long.datas[0];
    const uint8_t item    = printer_data_long.datas[1];
    const bool    is_read = (item == 0xFFu);   // 0xFF = 回读当前配置
    const uint8_t value   = (printer_data_long.data_length >= 3u)
                            ? printer_data_long.datas[2] : 0u;
    const uint8_t persist = (printer_data_long.data_length >= 4u)
                            ? printer_data_long.datas[3] : 1u;

    uint8_t status;
    if (slot != bambubus_ams_num())
        status = 1u;
    else if (is_read)
        status = 0u;                              // 只读，不需要检查动作状态
    else if (motion_control_busy())
        status = 4u;                              // 正在送料/退料，拒绝改配置
    else if (item == 0u)
    {
        // 一次写两项：payload = [slot, 0, 退料长度(mm), 档位, persist]
        if (printer_data_long.data_length < 5u)
        {
            status = 2u;
        }
        else
        {
            const uint8_t retract_mm2 = printer_data_long.datas[2];
            const uint8_t tier2       = printer_data_long.datas[3];
            const uint8_t per2        = printer_data_long.datas[4] ? 1u : 0u;
            status = (uint8_t)runtime_cfg_write_retract_mm100((uint16_t)retract_mm2, per2 != 0u);
            if (status == 0u) status = (uint8_t)runtime_cfg_write_tier(tier2, per2 != 0u);
        }
    }
    else if (item == 1u)
        status = (uint8_t)runtime_cfg_write_retract_mm100((uint16_t)value, persist != 0u);
    else if (item == 2u)
        status = (uint8_t)runtime_cfg_write_tier(value, persist != 0u);
    else
        status = 2u;

    if (status == 0u)
    {
        motion_control_refresh_tier();
        motion_control_refresh_pull_back();
    }

    s_cfg_rsp[0] = status;
    s_cfg_rsp[1] = is_read ? (uint8_t)(runtime_cfg_retract_mm() * 100.0f + 0.5f) : item;
    s_cfg_rsp[2] = is_read ? runtime_cfg_tier()
                           : (uint8_t)(runtime_cfg_retract_mm() * 100.0f + 0.5f);
    s_cfg_rsp[3] = runtime_cfg_is_custom() ? 1u : 0u;

    bambubus_long_packet_data data;
    data.datas = s_cfg_rsp;
    data.data_length = 4u;
    data.package_number = (uint16_t)(printer_data_long.package_number & 0xFF00u);
    data.type = CMD_CFG_RSP;
    data.source_address = printer_data_long.target_address;
    data.target_address = printer_data_long.source_address;
    bambubus_long_package_get(&data);

    // 写成功且已落 Flash：自动走一次静默重启（复用 0x04A0 状态机）。
    // 目的：让 BMCU 以新配置重新注册，序列号随之更新；避免用户手动断电重启。
    // 只落内存（persist=0）时不重启，否则改动会丢。
    if (status == 0u && !is_read && persist != 0u && !vendor_mute_pending())
        vendor_mute_arm(10000u);
}
#if BMCU_MUTE_TEST
// ===== 静默实验：注册后 60 秒，完全静默 30 秒，验证打印机会不会重新发现 =====
static bool     s_mute_init  = false;
static bool     s_mute_fired = false;
static uint32_t s_mute_base  = 0u;
static uint32_t s_mute_until = 0u;
#endif


static uint8_t online_detect_prefix_now = 0x0Cu;
static bool have_registered = false;
static uint8_t online_detect_phase = 0u;

bool bambubus_registered(void)
{
    return have_registered;
}

bool bambubus_arrange_wait(void)
{
#if BMCU_AMS_AUTO
    return auto_arrange_wait;
#else
    return false;
#endif
}

#if BMCU_AMS_AUTO
static uint8_t online_detect_make_token(void)
{
    const volatile uint8_t *uid = (const volatile uint8_t *)0x1FFFF7E8u;
    uint32_t h = time_ticks32();
    for (uint8_t i = 0u; i < 12u; ++i)
    {
        h ^= uid[i];
        h *= 0x01000193u;
    }
    uint8_t token = (uint8_t)(h & 0x1Fu);
    return token ? token : 0x1Fu;
}
#endif

static inline void online_detect_reset(void)
{
    have_registered = false;
#if BMCU_AMS_AUTO
    online_detect_prefix_now = online_detect_make_token();
#else
    online_detect_prefix_now = 0x0Cu;
#endif
    online_detect_phase = 0u;
}

bambubus_package_type get_packet_type(unsigned char *buf, int length)
{
    if (!buf || length < 7 || length > 1280) return bambubus_package_type::none;
    if (buf[0] != 0x3D) return bambubus_package_type::none;
    if (!package_check_crc16(buf, length)) return bambubus_package_type::none;

    if (buf[1] == 0xC5)
    {
        if (length != buf[2]) return bambubus_package_type::none;
        switch (buf[4])
        {
        case 0x03:
            if (length < 12) return bambubus_package_type::none;
            return bambubus_package_type::filament_motion_short;
        case 0x04:
            if (length < 13) return bambubus_package_type::none;
            return bambubus_package_type::filament_motion_long;
        case 0x05:
            if (length < 8 || (buf[5] == 1u && length < 26)) return bambubus_package_type::none;
            return bambubus_package_type::online_detect;
        case 0x06:
            return bambubus_package_type::REQx6;
        case 0x07:
            return bambubus_package_type::NFC_detect;
        case 0x08:
            if (length < 45) return bambubus_package_type::none;
            return bambubus_package_type::set_filament_info;
        case 0x20:
            return bambubus_package_type::heartbeat;
        default:
            return bambubus_package_type::ETC;
        }
    }
    else if ((buf[1] == 0x05) || (buf[1] == 0x04))
    {
        if (length < 15 || length != ((int)buf[4] | ((int)buf[5] << 8)))
            return bambubus_package_type::none;
        bambubus_long_package_analysis(buf, length, &printer_data_long);

        bool target_matches = (printer_data_long.target_address == host_device_type_ams);
#if BMCU_AMS_AUTO
        if (!target_matches && have_registered && !auto_arrange_wait)
        {
            const uint16_t slot_address = (uint16_t)(host_device_type_ams +
                (uint16_t)AMS_ADDR_STRIDE * (uint16_t)auto_ams_num);
            target_matches = (printer_data_long.target_address == slot_address);
        }
#endif
        // 供应商指令（总线哨兵控制静默/诊断）不校验目标地址：源地址是 0x5347（"SG"），
        // 归属改由 payload[0] 的 slot 判定（见 get_package_diag_request）
        if (printer_data_long.type == 0x4A0)
            return bambubus_package_type::vendor_mute;
        if (printer_data_long.type == 0x4A1)
            return bambubus_package_type::diag_req;

        if (printer_data_long.type == 0x4A3)
            return bambubus_package_type::cfg_write;

        if (!target_matches)
            return bambubus_package_type::none;

        switch (printer_data_long.type)
        {
        case 0x21A:
            if (printer_data_long.data_length < 1u) return bambubus_package_type::none;
            return bambubus_package_type::mc_online;
        case 0x211:
            if (printer_data_long.data_length < 2u) return bambubus_package_type::none;
            return bambubus_package_type::read_filament_info;
        case 0x218:
            if (printer_data_long.data_length < 34u) return bambubus_package_type::none;
            return bambubus_package_type::set_filament_info_type2;
        case 0x103:
            if (printer_data_long.data_length < 1u) return bambubus_package_type::none;
            return bambubus_package_type::version;
        case 0x402:
            return bambubus_package_type::serial_number;
        case 0x4A1:                      // 诊断请求（目标地址正好是本槽位时也走这里）
            return bambubus_package_type::diag_req;
        case 0x4A0:                      // 总线哨兵下发的静默指令
            return bambubus_package_type::vendor_mute;
        default:
            return bambubus_package_type::ETC;
        }
    }
    return bambubus_package_type::none;
}
uint8_t package_num = 0;

uint8_t get_filament_left_char(const _ams *ams)
{
    uint8_t data = 0u;

    for (uint8_t i = 0; i < 4u; i++)
    {
        if (!ams->filament[i].online) continue;

        data |= (uint8_t)(1u << (i << 1));
        if (ams->filament[i].motion != _filament_motion::idle)
            data |= (uint8_t)(2u << (i << 1));
    }

    return data;
}

static uint32_t time_sendout_onuse_ticks[4] = {};
static uint8_t last_before_on_use_motion_flag = 0x00;
static uint8_t count_on_use = 0u;
bool set_motion(unsigned char read_num, unsigned char statu_flags, unsigned char fliment_motion_flag, uint8_t ams_num)
{
    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    if (ams_num != fixed_ams_num) return false;

    _ams *ams_ptr = &ams[local_ams_idx];

    if (read_num < 4)
    {
        const uint8_t ch = (uint8_t)read_num;

        const bool is_send_out      = ((statu_flags == 0x03) && (fliment_motion_flag == 0x00));
        const bool is_before_on_use = ((statu_flags == 0x09) && ((fliment_motion_flag == 0x7F) || (fliment_motion_flag == 0xA5)));
        const bool is_stop_on_use   = ((statu_flags == 0x07) && (fliment_motion_flag == 0x00));
        const bool is_on_use        = ((statu_flags == 0x07) && (fliment_motion_flag == 0x7F));
        const bool is_before_pullb  = ((statu_flags == 0x09) && (fliment_motion_flag == 0x3F));

        if (is_before_on_use &&
            ams_ptr->filament[ch].motion != _filament_motion::send_out &&
            ams_ptr->filament[ch].motion != _filament_motion::before_on_use)
            return true;

        uint32_t &t_sendout_onuse = time_sendout_onuse_ticks[ch];

        const uint8_t loaded = ams_state_get_loaded();
        const bool allow_any = (loaded == 0xFFu) || (loaded == ch);
        const bool allow_stop = (loaded == ch);

        const bool accept =
            (is_send_out) ||
            (is_before_on_use && allow_any) ||
            (is_on_use        && allow_any) ||
            (is_stop_on_use   && allow_stop) ||
            (is_before_pullb  && allow_stop);

        if (accept)
        {
            if (ams_ptr->now_filament_num != ch)
            {
                if (ams_ptr->now_filament_num < 4)
                {
                    const uint8_t prev = ams_ptr->now_filament_num;
                    ams_ptr->filament[prev].motion = _filament_motion::idle;
                    ams_ptr->filament_use_flag = 0x00;
                    ams_ptr->pressure = 0xF9C6;
                    time_sendout_onuse_ticks[prev] = 0u;
                }
                bus_now_ams_num = local_ams_idx;
                ams_ptr->now_filament_num = ch;
            }
        }

        if (is_send_out)
        {
            t_sendout_onuse = 0u;
            count_on_use = 0u;
            last_before_on_use_motion_flag = 0x00u;

            const _filament_motion prev = ams_ptr->filament[ch].motion;

            if (prev != _filament_motion::send_out && ams_state_get_loaded() != 0xFFu)
                ams_state_set_unloaded(0xFFu);

            ams_ptr->filament[ch].motion = _filament_motion::send_out;
            ams_ptr->filament_use_flag = 0x02;
            ams_ptr->pressure = 0x4700;
        }
        else if (is_before_on_use)
        {
            t_sendout_onuse = 0u;
            count_on_use = 0u;

            if (!allow_any) return true;

            last_before_on_use_motion_flag = fliment_motion_flag;

            const _filament_motion prev = ams_ptr->filament[ch].motion;

            ams_ptr->filament[ch].motion = _filament_motion::before_on_use;
            ams_ptr->filament_use_flag = 0x04;

            if (fliment_motion_flag == 0x7F)
            {
                ams_ptr->pressure = 0x1E34;
            }
            else
            {
                ams_ptr->pressure = (prev == _filament_motion::send_out) ? 0x4700 : 0x2B00;
            }

            ams_state_claim_loaded(ch);
        }
        else if (is_stop_on_use)
        {
            t_sendout_onuse = 0u;

            if (!allow_stop) return true;

            const _filament_motion prev = ams_ptr->filament[ch].motion;

            if (prev == _filament_motion::on_use ||
                prev == _filament_motion::before_on_use)
            {
                ams_ptr->filament[ch].motion = _filament_motion::stop_on_use;
            }

            ams_ptr->filament_use_flag = 0x04;
            ams_ptr->pressure = 0x2B00;

            if (prev == _filament_motion::before_on_use && last_before_on_use_motion_flag == 0x7F)
            {
                ams_ptr->pressure = 0x1E34;
            }
        }
        else if (is_on_use)
        {
            if (!allow_any) return true;

            const _filament_motion prev = ams_ptr->filament[ch].motion;

            if (prev == _filament_motion::send_out)
            {
                if (time_hw_tpms != 0u)
                {
                    const uint32_t now = time_ticks32();
                    if (t_sendout_onuse == 0u) t_sendout_onuse = now;

                    const uint32_t dt = (uint32_t)(now - t_sendout_onuse);
                    const uint32_t lim = 15000u * (uint32_t)time_hw_tpms;

                    if (dt < lim)
                    {
                        ams_ptr->filament_use_flag = 0x04;
                        ams_ptr->pressure = 0x2B00;
                        return true;
                    }

                    t_sendout_onuse = 0u;
                }
                else
                {
                    ams_ptr->filament_use_flag = 0x04;
                    ams_ptr->pressure = 0x2B00;
                    return true;
                }
            }

            t_sendout_onuse = 0u;

            ams_ptr->filament[ch].motion = _filament_motion::on_use;
            ams_ptr->filament_use_flag = 0x04;

            if (ams_ptr->pressure != 0xF06Fu) ams_ptr->pressure = 0x2B00;

            if (last_before_on_use_motion_flag == 0x7F && count_on_use < 5)
            {
                count_on_use++;
                ams_ptr->pressure = 0x1E34;
            }

            ams_state_set_loaded(ch);
        }
        else if (is_before_pullb)
        {
            t_sendout_onuse = 0u;

            if (!allow_stop) return true;

            const _filament_motion prev = ams_ptr->filament[ch].motion;

            if (prev == _filament_motion::on_use ||
                prev == _filament_motion::before_on_use ||
                prev == _filament_motion::stop_on_use)
            {
                ams_ptr->filament[ch].motion = _filament_motion::before_pull_back;
            }

            ams_ptr->filament_use_flag = 0x04;
            ams_ptr->pressure = 0x2B00;

            ams_state_set_unloaded(ch);
        }
        else if (statu_flags == 0x09)
        {
            t_sendout_onuse = 0u;
            ams_ptr->filament_use_flag = 0x04;
            ams_ptr->pressure = 0x2B00;
        }
    }
    else if (read_num == 0xFF)
    {
        if ((statu_flags == 0x03) && (fliment_motion_flag == 0x00))
        {
            if (ams_ptr->now_filament_num < 4)
            {
                const uint8_t ch = ams_ptr->now_filament_num;
                const _filament_motion m = ams_ptr->filament[ch].motion;

                time_sendout_onuse_ticks[ch] = 0u;

                if (m == _filament_motion::before_pull_back ||
                    m == _filament_motion::on_use ||
                    m == _filament_motion::before_on_use ||
                    m == _filament_motion::stop_on_use)
                {
                    ams_ptr->filament[ch].motion = _filament_motion::pull_back;
                    ams_ptr->filament_use_flag = 0x02;
                }

                ams_ptr->pressure = 0x4700;
                ams_state_set_unloaded(ch);
            }
        }
        else if (statu_flags == 0x01)
        {
            const uint8_t ch = ams_ptr->now_filament_num;
            if (ch < 4 && ams_ptr->filament_use_flag != 0x04)
                ams_state_set_unloaded(ch);
        }
        else
        {
            if (ams_ptr->now_filament_num < 4)
            {
                const uint8_t ch = ams_ptr->now_filament_num;
                const _filament_motion m = ams_ptr->filament[ch].motion;

                if (m == _filament_motion::on_use ||
                    m == _filament_motion::before_on_use ||
                    m == _filament_motion::stop_on_use)
                {
                    return true;
                }
            }

            for (uint8_t i = 0; i < 4; i++)
            {
                ams_ptr->filament[i].motion = _filament_motion::idle;
                time_sendout_onuse_ticks[i] = 0u;
            }

            ams_ptr->filament_use_flag = 0x00;
            ams_ptr->pressure = 0xF9C6;
            ams_ptr->now_filament_num = 0xFF;
            ams_state_set_unloaded(0xFFu);
        }
    }

    return true;
}
// 3D C5 0C C8 03 00 07 00 7F 02 36 54
struct bambubus_printer_motion_package_struct
{
    uint8_t magic_byte;
    uint8_t flag;
    uint8_t length;
    uint8_t crc8;
    uint8_t command;
    uint8_t ams_num;
    uint8_t statu_flag;
    uint8_t filamnet_channel;
    uint8_t motion_flag;
    uint8_t unknow;
    uint16_t crc16;
} __attribute__((packed));
struct bambubus_ams_motion_package_struct
{
    uint8_t magic_byte = 0x3D;
    uint8_t flag = 0xC0;
    uint8_t length = 0x2C;
    uint8_t crc8;
    uint8_t command = 0x03;
    uint8_t ams_num = 0;
    uint8_t unknow1 = 0x00;
    uint8_t filament_use_flag = 0x00;
    uint8_t filament_channel = 0x00;
    float meters = 0;
    uint16_t pressure = 0;
    uint16_t unknow2 = 0xFFFF;
    uint8_t unknow3[12];
    uint8_t filament_stu_flag = 0x00;
    uint32_t last1 = 0xFFFFFFFF;
    uint32_t last2 = 0x01010101;
    uint8_t filament_channel_2 = 0x00;
    uint8_t last4 = 0x00;
    uint16_t last5 = 0x0000;
    uint16_t crc16;
} __attribute__((packed));
// 3D F0 2C C1 03 00 00 00 FF 00 00 00 00 6F F0 FB FF 36 00 00 00 F8 FF F7 FF 00 00 27 00 55 F8 EE F9 F0 B7 BA B9 B2 00 00 00 00 88 E6
// 3D D0 2C D1 03 03 00 02 00 00 00 80 3F FF FF FF FF 36 00 00 00 00 00 00 00 00 00 27 00 55 FF FF FF FF 01 01 01 01 00 00 00 00 15 95
static const bambubus_ams_motion_package_struct _bambubus_ams_motion_package_struct_init_data = {
    0x3D,       // magic_byte
    0xC0,       // flag
    0x2C,       // length
    0x00,       // crc8
    0x03,       // command
    0x00,       // ams_num
    0x00,       // unknow1
    0x00,       // filament_use_flag
    0x00,       // filament_channel
    0.0f,       // meters
    0x0000,     // pressure
    0xFFFF,     // unknow2
    {           // unknow3[12]
        0x36, 0x00, 0x00, 0x00, 0xF8, 0xFF, 0xF7, 0xFF, 0x00, 0x00, 0x27, 0x00
    },
    0x00,           // filament_stu_flag
    0xF6F2F4FB,    // last1
    0xB1B4B7B5,    // last2
    0x00,           // filament_channel_2
    0x00,           // last4
    0x0000,         // last5
    0x0000          // crc16
};

struct before_on_use_sniff_row
{
    uint16_t pressure;
    uint16_t unknow2;
    uint8_t unknow3[12];
    uint32_t last1;
    uint32_t last2;
};

static const before_on_use_sniff_row before_on_use_sniff_7f_rows[] = {
    { 0x403Du, 0xFFF8u, { 0x36, 0x00, 0x00, 0x00, 0xF7, 0xFF, 0xF6, 0xFF, 0x00, 0x00, 0xD9, 0xFF }, 0xF3F4FA57u, 0xB4B5F0F7u }, // frame 55848
    { 0x3FE7u, 0xFEC9u, { 0x81, 0xE9, 0xCE, 0xF6, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xD9, 0xFF }, 0xF3F4FA57u, 0xB4B5F0F7u }, // frame 55854
    { 0x4006u, 0xF8D8u, { 0xBC, 0xEA, 0x56, 0xE8, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x2A, 0x06 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 55859
    { 0x3D8Eu, 0xF798u, { 0x6C, 0xEB, 0xB5, 0xE4, 0xF5, 0xFF, 0xF4, 0xFF, 0x00, 0x00, 0x0B, 0xFB }, 0xF3F4FA57u, 0xB4B5ECF7u }, // frame 55861
    { 0x1BC9u, 0x0168u, { 0xDE, 0x00, 0x1B, 0x04, 0xF5, 0xFF, 0xF4, 0xFF, 0x00, 0x00, 0xE7, 0xFE }, 0xF3F4FA57u, 0xB4B5ECF6u }, // frame 55872
    { 0x1B8Du, 0x024Au, { 0xDE, 0x01, 0x59, 0x06, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x1A, 0xFF }, 0xF3F4FA57u, 0xB4B5ECF6u }, // frame 55874
    { 0x1B71u, 0x0368u, { 0x66, 0x02, 0xBE, 0x07, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x36, 0xFF }, 0xF3F4FA57u, 0xB4B5ECF6u }, // frame 55876
    { 0x1B99u, 0x0487u, { 0x2B, 0x02, 0x61, 0x09, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xAE, 0x00 }, 0xF3F4FA57u, 0xB4B5ECF7u }, // frame 55878
    { 0x1C11u, 0x07F7u, { 0x53, 0x02, 0x14, 0x0C, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x98, 0x00 }, 0xF3F4FA57u, 0xB4B5ECF7u }, // frame 55884
    { 0x1E4Fu, 0x056Au, { 0x57, 0x01, 0x39, 0x08, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xAE, 0x00 }, 0xF3F4FA57u, 0xB4B5ECF7u }, // frame 55893
    { 0x1DB5u, 0x06A0u, { 0xA3, 0x06, 0xE0, 0x08, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x33, 0x02 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 55907
    { 0x1D86u, 0x054Cu, { 0x7E, 0x06, 0x69, 0x07, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x86, 0x01 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 55909
    { 0x1D42u, 0x04F8u, { 0x00, 0x04, 0xDE, 0x07, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x3D, 0x01 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 55911
    { 0x1B83u, 0x0A32u, { 0x2D, 0x01, 0x73, 0x0F, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xA3, 0x00 }, 0xF3F4FB57u, 0xB4B5EDF6u }, // frame 55918
    { 0x1C70u, 0x058Au, { 0xFE, 0x01, 0x47, 0x08, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xD3, 0x00 }, 0xF3F4FB57u, 0xB4B5EEF6u }, // frame 55929
    { 0x1BE9u, 0x0980u, { 0x41, 0x01, 0xA6, 0x0D, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x9E, 0x00 }, 0xF3F4FB57u, 0xB4B5EEF7u }, // frame 55934
    { 0x1C04u, 0x0A51u, { 0x52, 0x05, 0xEE, 0x0E, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x33, 0x02 }, 0xF3F4FB57u, 0xB4B5EFF7u }, // frame 55940
    { 0x1D9Au, 0x05B7u, { 0xDC, 0x03, 0x74, 0x08, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xD3, 0x00 }, 0xF3F4FB57u, 0xB4B5EFF7u }, // frame 55946
    { 0x1D3Du, 0x0583u, { 0x86, 0x02, 0x4E, 0x08, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xB5, 0x00 }, 0xF3F4FB57u, 0xB4B5F0F6u }, // frame 55948
    { 0x1B9Eu, 0x09AAu, { 0x39, 0x01, 0x0B, 0x0F, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x97, 0x00 }, 0xF3F4FB57u, 0xB4B5F0F7u }, // frame 55953
    { 0x1C75u, 0x09C6u, { 0xCE, 0x05, 0x64, 0x0D, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xC3, 0xFE }, 0xF3F4FB57u, 0xB4B5F0F6u }, // frame 55959
    { 0x1D12u, 0x0642u, { 0x52, 0x02, 0xF1, 0x08, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x6A, 0x01 }, 0xF3F4FB57u, 0xB4B5F0F7u }, // frame 55965
    { 0x1C4Cu, 0x09FFu, { 0x4D, 0x05, 0x52, 0x0F, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x9F, 0x00 }, 0xF3F4FB57u, 0xB4B5F0F7u }, // frame 55974
    { 0x1E28u, 0x05C0u, { 0x82, 0x06, 0xE3, 0x07, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x9F, 0x00 }, 0xF3F4FB57u, 0xB4B5F0F6u }, // frame 55978
    { 0x1D59u, 0x057Cu, { 0x6A, 0x02, 0x31, 0x08, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x52, 0x01 }, 0xF3F4FB57u, 0xB4B5F0F7u }, // frame 55981
    { 0x1CD9u, 0x0852u, { 0x8E, 0x04, 0x8C, 0x0A, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xFB, 0x01 }, 0xF3F4FB57u, 0xB4B5F0F6u }, // frame 55996
    { 0x1CD7u, 0x070Cu, { 0x24, 0x03, 0x92, 0x09, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x2A, 0x01 }, 0xF3F4FB57u, 0xB4B5F0F7u }, // frame 56000
    { 0x1B86u, 0x0CC8u, { 0x40, 0x01, 0xC3, 0x11, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x9E, 0x00 }, 0xF3F4FA57u, 0xB4B5F0F7u }, // frame 56006
    { 0x1C48u, 0x0E01u, { 0x06, 0x05, 0xE5, 0x10, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x8A, 0x00 }, 0xF3F4FA57u, 0xB4B5F0F6u }, // frame 56010
    { 0x1D86u, 0x0B06u, { 0xE2, 0x05, 0xF8, 0x0C, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xFB, 0x01 }, 0xF3F4FA57u, 0xB4B5EFF6u }, // frame 56012
    { 0x1E07u, 0x0A1Bu, { 0xF4, 0x04, 0x69, 0x0C, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x6A, 0x01 }, 0xF3F4FA57u, 0xB4B5EFF7u }, // frame 56014
    { 0x1E28u, 0x0A08u, { 0xFD, 0x02, 0x84, 0x0C, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x19, 0x01 }, 0xF3F4FA57u, 0xB4B5EFF6u }, // frame 56016
    { 0x1D08u, 0x08B3u, { 0x6D, 0x02, 0xDD, 0x0A, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xAE, 0x00 }, 0xF3F4FA57u, 0xB4B5EFF7u }, // frame 56022
    { 0x1CE6u, 0x0AC4u, { 0x8D, 0x03, 0x87, 0x0C, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x19, 0x01 }, 0xF3F4FA57u, 0xB4B5EEF7u }, // frame 56033
    { 0x1C64u, 0x0A42u, { 0x1C, 0x03, 0x2A, 0x15, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xE6, 0x00 }, 0xF3F4FA57u, 0xB4B5EEF7u }, // frame 56035
    { 0x1CE0u, 0x0AE0u, { 0xFF, 0x03, 0x24, 0x0D, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x3D, 0x01 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 56045
    { 0x1CEEu, 0x0AADu, { 0xC2, 0x02, 0xDB, 0x0C, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xFD, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 56047
    { 0x1D00u, 0x0A5Du, { 0x10, 0x02, 0xC5, 0x0C, 0xF4, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xD3, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 56049
    { 0x1CF7u, 0x09D4u, { 0xDE, 0x01, 0x2A, 0x0D, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xBB, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 56051
    { 0x1BCDu, 0x0C34u, { 0x03, 0x02, 0x35, 0x11, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x8D, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 56057
    { 0x1B9Du, 0x0EFDu, { 0x08, 0x02, 0xEB, 0x14, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0xCD, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 56064
    { 0x1E0Eu, 0x0AB0u, { 0x09, 0x05, 0xD5, 0x0C, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0xCD, 0x01 }, 0xF3F4FA57u, 0xB4B5EDF6u }, // frame 56070
    { 0x1AF0u, 0x0E87u, { 0x3D, 0x01, 0xE9, 0x13, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x8C, 0x00 }, 0xF3F4FA57u, 0xB4B5EDF7u }, // frame 56082
    { 0x1E26u, 0x0B3Du, { 0x8B, 0x01, 0xF1, 0x0C, 0xF3, 0xFF, 0xF2, 0xFF, 0x00, 0x00, 0x9E, 0x00 }, 0xF3F4FB57u, 0xB4B5EDF7u }, // frame 56101
    { 0x1E42u, 0x0AFDu, { 0x45, 0x01, 0xCA, 0x0C, 0xF4, 0xFF, 0xF3, 0xFF, 0x00, 0x00, 0x8C, 0x00 }, 0xF3F4FB57u, 0xB4B5EDF7u }, // frame 56103
};

static uint8_t before_on_use_sniff_7f_active = 0u;
static uint8_t before_on_use_sniff_7f_index  = 0u;
static uint8_t before_on_use_sniff_7f_channel = 0xFFu;

void get_package_motion(bambubus_printer_motion_package_struct *package_recv, int length)
{
    if (!package_recv || length < (int)sizeof(*package_recv)) return;
    if (bus_port_to_host.send_data_len != 0) return;
    uint8_t *out = bus_port_to_host.tx_build_buf();

    bambubus_printer_motion_package_struct in;
    memcpy(&in, package_recv, sizeof(in));

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    if (in.ams_num != fixed_ams_num) return;

    const uint8_t ams_idx = local_ams_idx;
    if (!ams[ams_idx].online) return;

    _ams *ams_ptr = &ams[ams_idx];
    if (!set_motion(in.filamnet_channel, in.statu_flag, in.motion_flag, fixed_ams_num)) return;

    auto *package_send = (bambubus_ams_motion_package_struct *)out;
    memcpy(package_send, &_bambubus_ams_motion_package_struct_init_data, sizeof(*package_send));

    const uint8_t ch = ams_ptr->now_filament_num;
    const bool is_idle = (ch == 0xFF);
    const uint16_t pressure = is_idle ? 0xFF74 : ams_ptr->pressure;

    package_send->flag = 0xC0 | (uint8_t)(package_num << 3);
    package_send->ams_num = fixed_ams_num;
    package_send->filament_use_flag = is_idle ? 0x00 : ams_ptr->filament_use_flag;
    package_send->filament_channel = ch;
    package_send->filament_channel_2 = ch;

    if (ch < 4u)
    {
        ams_ptr->filament[ch].meters = motion_control_filament_meters(ch);
        memcpy(&package_send->meters, &ams_ptr->filament[ch].meters, sizeof(package_send->meters));
    }

    memcpy(&package_send->pressure, &pressure, sizeof(pressure));

    if (is_idle)
        package_send->unknow2 = 0x0008;

    package_send->filament_stu_flag = get_filament_left_char(ams_ptr);

    const bool replay_before_on_use_7f =
        (ch < 4u) &&
        (ams_ptr->filament[ch].motion == _filament_motion::before_on_use) &&
        (ams_ptr->filament_use_flag == 0x04u) &&
        (last_before_on_use_motion_flag == 0x7Fu);

    if (!replay_before_on_use_7f)
    {
        before_on_use_sniff_7f_active = 0u;
        before_on_use_sniff_7f_index = 0u;
        before_on_use_sniff_7f_channel = 0xFFu;
    }

    if (replay_before_on_use_7f)
    {
        if (!before_on_use_sniff_7f_active || before_on_use_sniff_7f_channel != ch)
        {
            before_on_use_sniff_7f_active = 1u;
            before_on_use_sniff_7f_index = 0u;
            before_on_use_sniff_7f_channel = ch;
        }

        const uint8_t rows_count = (uint8_t)(sizeof(before_on_use_sniff_7f_rows) / sizeof(before_on_use_sniff_7f_rows[0]));
        const uint8_t idx = before_on_use_sniff_7f_index;

        if (idx < rows_count)
        {
            const before_on_use_sniff_row &row = before_on_use_sniff_7f_rows[idx];

            package_send->pressure = row.pressure;
            package_send->unknow2 = row.unknow2;
            memcpy(package_send->unknow3, row.unknow3, sizeof(row.unknow3));

            memcpy(out + 29, &row.last1, sizeof(row.last1));
            memcpy(out + 33, &row.last2, sizeof(row.last2));

            before_on_use_sniff_7f_index = (uint8_t)(idx + 1u);
        }
        else
        {
            package_send->pressure = 0x1E34u;
            package_send->unknow2 = 0x0AFDu;
        }
    }
    else if (pressure == 0xF06Fu)
    {
        package_send->pressure = 0xF06Fu;
        package_send->unknow2 = 0x1CE7u;
    }

    package_num = (package_num < 7u) ? (uint8_t)(package_num + 1u) : 0u;

    package_add_crc(out, sizeof(bambubus_ams_motion_package_struct));
    bus_port_to_host.send_data_len = sizeof(bambubus_ams_motion_package_struct);
}

// 3D C5 0D F1 04 00 01 00 03 FF 00 B2 C4
struct bambubus_printer_stu_motion_package_struct
{
    uint8_t magic_byte;
    uint8_t flag;
    uint8_t length;
    uint8_t crc8;
    uint8_t command;
    uint8_t ams_num;
    uint8_t statu_flag;
    uint8_t motion_flag;
    uint8_t unknow1;
    uint8_t filamnet_channel;
    uint8_t unknow2;
    uint16_t crc16;
} __attribute__((packed));
static_assert(sizeof(bambubus_printer_stu_motion_package_struct) == 13, "packed size mismatch");

struct bambubus_ams_stu_motion_package_struct
{
    uint8_t magic_byte = 0x3D;
    uint8_t flag = 0xC0;
    uint8_t length = 0x3C;
    uint8_t crc8;
    uint8_t command = 0x04;
    uint8_t ams_num_stu = 0;
    uint16_t temperature = 0; // 温度，单位0.1℃
    uint8_t humidity = 0;     // 湿度，单位%
    uint8_t filament_online_flag[3];
    uint8_t filament_channel_stu = 0x00;
    uint8_t filament_flag_wait_NFC = 0x00;
    uint8_t unknow_stu[3];
    uint8_t ams_num = 0;
    uint8_t unknow1 = 0x00;
    uint8_t filament_use_flag = 0x00;
    uint8_t filament_channel = 0x00;
    float meters = 0;
    uint16_t pressure = 0;
    uint16_t unknow2 = 0xFFFF;
    uint8_t unknow3[12];
    uint8_t filament_stu_flag = 0x00;
    uint32_t last1 = 0xFFFFFFFF;
    uint32_t last2 = 0x01010101;
    uint32_t last3 = 0x00000000;
    uint32_t last4 = 0xFFFFFFFF;
    uint16_t crc16;
} __attribute__((packed));

static const bambubus_ams_stu_motion_package_struct _bambubus_ams_stu_motion_package_struct_init_data = {
    0x3D,       // magic_byte
    0xC0,       // flag
    0x3C,       // length
    0x00,       // crc8
    0x04,       // command
    0x00,       // ams_num_stu
    0x0000,     // temperature
    0x00,       // humidity
    {0x00,0x00,0x00}, // filament_online_flag[3]
    0x00,       // filament_channel_stu
    0x00,       // filament_flag_wait_NFC
    {0x00,0x00,0x00}, // unknow_stu[3]
    0x00,       // ams_num
    0x00,       // unknow1
    0x00,       // filament_use_flag
    0x00,       // filament_channel
    0.0f,       // meters
    0x0000,     // pressure
    0xFFFF,     // unknow2
    {           // unknow3[12]
        0x36, 0x00, 0x00, 0x00, 0xF9, 0xFF, 0xF8, 0xFF, 0x00, 0x00, 0x27, 0x00
    },
    0x00,           // filament_stu_flag
    0xF6F2F4FB,    // last1
    0xB1B4B7B5,    // last2
    0x00000000,    // last3
    0xFFFFFFFF,    // last4
    0x0000          // crc16
};
void get_package_stu_motion(bambubus_printer_stu_motion_package_struct *package_recv, int length)
{
    if (!package_recv || length < (int)sizeof(*package_recv)) return;
    if (bus_port_to_host.send_data_len != 0) return;
    uint8_t *out = bus_port_to_host.tx_build_buf();

    bambubus_printer_stu_motion_package_struct in;
    memcpy(&in, package_recv, sizeof(in));

    unsigned char filament_flag_on  = 0x00;
    unsigned char filament_flag_NFC = 0x00;

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    if (in.ams_num != fixed_ams_num) return;

    const uint8_t ams_idx = local_ams_idx;
    if (!ams[ams_idx].online) return;

    _ams *ams_ptr = &ams[ams_idx];

    for (uint8_t i = 0; i < 4u; i++)
        if (ams_ptr->filament[i].online)
            filament_flag_on |= (uint8_t)(1u << i);

    if (!set_motion(in.filamnet_channel, in.statu_flag, in.motion_flag, fixed_ams_num)) return;

    auto *package_send = (bambubus_ams_stu_motion_package_struct *)out;
    memcpy(package_send, &_bambubus_ams_stu_motion_package_struct_init_data, sizeof(*package_send));

    int16_t temperature = (int16_t)(
        ams_ptr->filament[0].compartment_temperature +
        ams_ptr->filament[1].compartment_temperature +
        ams_ptr->filament[2].compartment_temperature +
        ams_ptr->filament[3].compartment_temperature
    );
    temperature = (int16_t)(temperature * 10);
    if (temperature < 0) temperature = 0;
    temperature = (int16_t)(temperature >> 2);

    uint16_t humidity = (uint16_t)(
        ams_ptr->filament[0].compartment_humidity +
        ams_ptr->filament[1].compartment_humidity +
        ams_ptr->filament[2].compartment_humidity +
        ams_ptr->filament[3].compartment_humidity
    );
    humidity = (uint16_t)(humidity >> 2);

    const uint8_t ch = ams_ptr->now_filament_num;
    const bool is_idle = (ch == 0xFF);
    const uint16_t pressure = is_idle ? 0xFF74 : ams_ptr->pressure;

    package_send->flag = 0xC0 | (uint8_t)(package_num << 3);
    package_send->ams_num_stu = fixed_ams_num;
    package_send->temperature = (uint16_t)temperature;
    package_send->humidity = (uint8_t)humidity;

    const uint8_t on = (uint8_t)(filament_flag_on - filament_flag_NFC);
    package_send->filament_online_flag[0] = on;
    package_send->filament_online_flag[1] = on;
    package_send->filament_online_flag[2] = on;

    package_send->filament_channel_stu = in.filamnet_channel;
    package_send->filament_flag_wait_NFC = filament_flag_NFC;

    package_send->ams_num = fixed_ams_num;
    package_send->filament_use_flag = is_idle ? 0x00 : ams_ptr->filament_use_flag;
    package_send->filament_channel = ch;

    if (ch < 4)
    {
        ams_ptr->filament[ch].meters = motion_control_filament_meters(ch);
        memcpy(&package_send->meters, &ams_ptr->filament[ch].meters, sizeof(package_send->meters));
    }

    memcpy(&package_send->pressure, &pressure, sizeof(pressure));

    package_send->filament_stu_flag = get_filament_left_char(ams_ptr);

    if (pressure == 0xF06Fu)
    {
        package_send->pressure = 0xF06Fu;
        package_send->unknow2 = 0x1CE7u;
    }

    package_add_crc(out, sizeof(bambubus_ams_stu_motion_package_struct));

    package_num = (package_num < 7u) ? (uint8_t)(package_num + 1u) : 0u;

    bus_port_to_host.send_data_len = sizeof(bambubus_ams_stu_motion_package_struct);
}

uint8_t online_detect_res[29] = {
    0x3D, 0xC0, 0x1D, 0xB4, 0x05, 0x01, 0x00,
    0x0D, 0x0E, 0xA0, '5', '5', '0', '0', 0x00, 0x00, '0', '0', '0', '0', 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00,
    0x33, 0xF0
};

extern unsigned char g_serial_packet[];

static inline void online_detect_build_packet(const uint8_t ams_num, const uint8_t subtype)
{
    online_detect_res[0] = 0x3D;
    online_detect_res[1] = 0xC0;
    online_detect_res[2] = 29;
    online_detect_res[3] = 0xB4;
    online_detect_res[4] = 0x05;
    online_detect_res[5] = subtype;
    online_detect_res[6] = ams_num;
    online_detect_res[7] = online_detect_prefix_now;
    memcpy(online_detect_res + 8, g_serial_packet + SERIAL_DISP_OFF, 16);

    package_add_crc(online_detect_res, 29);
}

void get_package_online_detect(unsigned char *buf, int length)
{
    if (!buf || length < 8) return;

#if BMCU_AMS_AUTO
    if (buf[5] == 0x03u)
    {
        if (length < 9 || buf[6] != 0xFFu) return;
        auto_arrange_wait = true;
        have_registered = false;
        auto_ams_num = 0u;
        online_detect_phase = 0u;
        return;
    }

    if (auto_arrange_wait) return;
#endif

    if (bus_port_to_host.send_data_len != 0) return;

    const uint8_t ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    if (ams_num >= 4u || local_ams_idx >= 4u) return;

    if (ams[local_ams_idx].online != true)
    {
        online_detect_reset();
        return;
    }

    if (buf[5] == 0x00u)
    {
        if (have_registered) return;

#if !BMCU_AMS_AUTO
        if (online_detect_phase == 0u)
        {
            online_detect_prefix_now = 0x0Cu;
            online_detect_phase = 1u;
        }
        else
        {
            online_detect_prefix_now = 0x0Au;
            online_detect_phase = 2u;
        }
#endif

        online_detect_build_packet(ams_num, 0x00u);

        uint8_t *out = bus_port_to_host.tx_build_buf();
        memcpy(out, online_detect_res, 29);
        bus_port_to_host.send_data_len = 29;
        return;
    }

    if (buf[5] != 0x01u || length < 26) return;

#if BMCU_AMS_AUTO
    if (buf[6] > 3u) return;
    online_detect_build_packet(ams_num, 0x01u);
    if (buf[7] != online_detect_prefix_now ||
        memcmp(online_detect_res + 8, buf + 8, 16) != 0)
        return;

    auto_ams_num = buf[6];
    have_registered = true;
    online_detect_phase = 3u;

    g_serial_packet[65] = auto_ams_num;
    online_detect_build_packet(auto_ams_num, 0x01u);
#else
    if (buf[6] != ams_num) return;

    online_detect_prefix_now = 0x0Au;
    online_detect_build_packet(ams_num, 0x01u);

    if (memcmp(online_detect_res + 7, buf + 7, 17) != 0)
        return;

    have_registered = true;
    online_detect_phase = 3u;
#endif

    uint8_t *out = bus_port_to_host.tx_build_buf();
    memcpy(out, online_detect_res, 29);
    bus_port_to_host.send_data_len = 29;
}

void get_package_long_packet_mc_online(unsigned char *buf, int length)
{
    (void)buf;
    (void)length;

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();

    if (printer_data_long.data_length < 1u) return;
    if (!ams[local_ams_idx].online) return;
    if (printer_data_long.datas[0] != fixed_ams_num) return;

    unsigned char resp[6] = {fixed_ams_num, 0x00, 0x00, 0x00, 0x00, 0x00};

    bambubus_long_packet_data data;
    data.datas = resp;
    data.data_length = sizeof(resp);
    data.package_number = printer_data_long.package_number;
    data.type = printer_data_long.type;
    data.source_address = printer_data_long.target_address;  // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;

    bambubus_long_package_get(&data);
}
unsigned char g_filament_packet[] =
    {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x47, 0x46, 0x42, 0x30, 0x30, 0x00, 0x00, 0x00,
        0x41, 0x42, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xDD, 0xB1, 0xD4, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x18, 0x01, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
void get_package_long_packet_filament(unsigned char *buf, int length)
{
    if (printer_data_long.data_length < 2u) return;
    (void)buf;
    (void)length;

    bambubus_long_packet_data data;

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    const uint8_t ams_num = printer_data_long.datas[0];
    const uint8_t filament_num = printer_data_long.datas[1];

    if (ams_num != fixed_ams_num || filament_num >= 4 || ams[local_ams_idx].online != true)
    {
        return;
    }

    _ams *ams_ptr = ams + local_ams_idx;
    g_filament_packet[0] = fixed_ams_num;
    g_filament_packet[1] = filament_num;
    memcpy(g_filament_packet + 19, ams_ptr->filament[filament_num].bambubus_filament_id, sizeof(ams_ptr->filament[filament_num].bambubus_filament_id));
    memcpy(g_filament_packet + 27, ams_ptr->filament[filament_num].name, sizeof(ams_ptr->filament[filament_num].name));
    g_filament_packet[59] = ams_ptr->filament[filament_num].color_R;
    g_filament_packet[60] = ams_ptr->filament[filament_num].color_G;
    g_filament_packet[61] = ams_ptr->filament[filament_num].color_B;
    g_filament_packet[62] = ams_ptr->filament[filament_num].color_A;
    memcpy(g_filament_packet + 79, &ams_ptr->filament[filament_num].temperature_max, 2);
    memcpy(g_filament_packet + 81, &ams_ptr->filament[filament_num].temperature_min, 2);

    data.datas = g_filament_packet;
    data.data_length = sizeof(g_filament_packet);
    data.package_number = printer_data_long.package_number;
    data.type = printer_data_long.type;
    data.source_address = printer_data_long.target_address;  // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;

    bambubus_long_package_get(&data);
}

unsigned char g_serial_packet[] = {15,
                                                     '0', 'E', 'A', '0', '3', '0', '3', '0', '3', '0', '3', '0', '0', '0', '0',
                                                     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                                     0x00,
                                                     0x0E, 0xA0, 0x30, 0x30, 0x30, 0x30, 0x00, 0x00,
                                                     0x30, 0x30, 0x30, 0x30,
                                                     0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                                     0x00,
                                                     0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00,
                                                     0x00};

static void bambubus_build_static_serial(void)
{
    const uint8_t ams_num = (uint8_t)(BMCU_AMS_AUTO ? 0u : BAMBU_BUS_AMS_NUM);
    seq_no_build(g_serial_packet, ams_num, BMCU_AMS_AUTO ? true : false);

    online_detect_reset();
    online_detect_res[6] = ams_num;
    memcpy(online_detect_res + 8, g_serial_packet + SERIAL_DISP_OFF, 16);
}

void get_package_long_packet_serial_number(unsigned char *buf, int length)
{
    (void)buf;
    (void)length;

    const uint8_t ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();

    if ((printer_data_long.data_length > 33) && (printer_data_long.datas[33] != ams_num))
    {
        return;
    }

    if (ams[local_ams_idx].online != true)
    {
        return;
    }

    g_serial_packet[65] = ams_num;

    bambubus_long_packet_data data;
    data.datas = g_serial_packet;
    data.data_length = sizeof(g_serial_packet);
    data.package_number = printer_data_long.package_number;
    data.type = printer_data_long.type;
    data.source_address = printer_data_long.target_address;  // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;
    bambubus_long_package_get(&data);
}

//0x0A // 10
//0x0B // 11
//0x14 // 20
//0x1E // 30
//0x28 // 40
//0x32 // 50
//0x3C // 60
//0x46 // 70
//0x50 // 80
//0x5A // 90
// ============================================================
// 版本号：01.<年>.<ISO周>.<当周构建号>
//
// 打印机显示规则：d[3] . d[2] . d[1] . d[0]
//                  major  year  week  build
//
// 例：MAJOR=1, YEAR=26, WEEK=47, BUILD=3  ->  显示 01.26.47.03
// ============================================================
// 版本号由 tools/gen_version.py 自动生成到 include/version_sg.h
// 格式: 01.年.ISO周.当周第几次构建      例: 01.26.47.01
#if defined(__has_include)
#  if __has_include("version_sg.h")
#    include "version_sg.h"
#  endif
#endif

#ifndef SG_VER_BUILD
#  define SG_VER_MAJOR 1
#  define SG_VER_YEAR  25
#  define SG_VER_WEEK  10
#  define SG_VER_BUILD 14
#endif

unsigned char g_version_packet_ams08[] = {
    (unsigned char)SG_VER_BUILD,   // [0] 构建号
    (unsigned char)SG_VER_WEEK,    // [1] ISO 周
    (unsigned char)SG_VER_YEAR,    // [2] 年（后两位）
    (unsigned char)SG_VER_MAJOR,   // [3] 主版本
    0x41, 0x4D, 0x53, 0x30, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
//unsigned char g_version_packet_ams2pro[] = {
//    0x00, 0x00, 0x00, 0x5A,
//    0x4E, 0x33, 0x46, 0x30, 0x35, 0x00, 0x00, 0x00,
//    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
//};


void get_package_long_packet_version(unsigned char *buf, int length)
{
    if (printer_data_long.data_length < 1u) return;
    (void)buf;
    (void)length;

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    const uint8_t ams_num = printer_data_long.datas[0];

    if (ams_num != fixed_ams_num || ams[local_ams_idx].online != true)
        return;

    g_version_packet_ams08[sizeof(g_version_packet_ams08) - 1u] = fixed_ams_num;

    bambubus_long_packet_data data;
    data.datas = g_version_packet_ams08;
    data.data_length = (uint16_t)sizeof(g_version_packet_ams08);
    data.package_number = printer_data_long.package_number;
    data.type = printer_data_long.type;
    data.source_address = printer_data_long.target_address;  // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;

    bambubus_long_package_get(&data);
}

unsigned char set_filament_res[] = {0x3D, 0xC0, 0x08, 0xB2, 0x08, 0x60, 0xB4, 0x04};
void get_package_set_filament(unsigned char *buf, int length)
{
    if (!buf || length < 45) return;

    if (bus_port_to_host.send_data_len != 0) return;
    uint8_t* out = bus_port_to_host.tx_build_buf();
    uint8_t b = buf[5];

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    uint8_t ams_num  = (b >> 4) & 0x0F;
    uint8_t read_num = (b >> 0) & 0x0F;

    if (ams_num != fixed_ams_num || read_num >= 4 || ams[local_ams_idx].online != true) return;

    _ams *ams_ptr = ams + local_ams_idx;
    memcpy(ams_ptr->filament[read_num].bambubus_filament_id, buf + 7, sizeof(ams_ptr->filament[read_num].bambubus_filament_id));
    ams_ptr->filament[read_num].color_R = buf[15];
    ams_ptr->filament[read_num].color_G = buf[16];
    ams_ptr->filament[read_num].color_B = buf[17];
    ams_ptr->filament[read_num].color_A = buf[18];
    memcpy(&ams_ptr->filament[read_num].temperature_min, buf + 19, 2);
    memcpy(&ams_ptr->filament[read_num].temperature_max, buf + 21, 2);
    memcpy(ams_ptr->filament[read_num].name, buf + 23, sizeof(ams_ptr->filament[read_num].name));
    ams_ptr->filament[read_num].name[19] = 0;
    memcpy(out, set_filament_res, sizeof(set_filament_res));
    bus_port_to_host.send_data_len = sizeof(set_filament_res);
}
unsigned char set_filament_res_type2[] = {0x00, 0x00, 0x00};
void get_package_set_filament_type2(unsigned char *buf, int length)
{
    if (printer_data_long.data_length < 34u) return;
    if (bus_port_to_host.send_data_len != 0) return;
    (void)buf;
    (void)length;

    bambubus_long_packet_data data;

    const uint8_t fixed_ams_num = bambubus_ams_num();
    const uint8_t local_ams_idx = bambubus_local_ams_index();
    const uint8_t ams_num  = printer_data_long.datas[0];
    const uint8_t read_num = printer_data_long.datas[1];

    if (ams_num != fixed_ams_num || read_num >= 4 || ams[local_ams_idx].online != true) return;

    _ams *ams_ptr = ams + local_ams_idx;

    memcpy(ams_ptr->filament[read_num].bambubus_filament_id,
           printer_data_long.datas + 2,
           sizeof(ams_ptr->filament[read_num].bambubus_filament_id));

    ams_ptr->filament[read_num].color_R = printer_data_long.datas[10];
    ams_ptr->filament[read_num].color_G = printer_data_long.datas[11];
    ams_ptr->filament[read_num].color_B = printer_data_long.datas[12];
    ams_ptr->filament[read_num].color_A = printer_data_long.datas[13];

    memcpy(&ams_ptr->filament[read_num].temperature_min, printer_data_long.datas + 14, 2);
    memcpy(&ams_ptr->filament[read_num].temperature_max, printer_data_long.datas + 16, 2);
    memset(ams_ptr->filament[read_num].name, 0, sizeof(ams_ptr->filament[read_num].name));
    memcpy(ams_ptr->filament[read_num].name, printer_data_long.datas + 18, 16);
    ams_ptr->filament[read_num].name[19] = 0;

    set_filament_res_type2[0] = fixed_ams_num;
    set_filament_res_type2[1] = read_num;
    set_filament_res_type2[2] = 0x00;

    data.datas = set_filament_res_type2;
    data.data_length = sizeof(set_filament_res_type2);

    data.package_number = printer_data_long.package_number;
    data.type = printer_data_long.type;
    data.source_address = printer_data_long.target_address;  // 保持本机 AMS 地址
    data.target_address = printer_data_long.source_address;

    bambubus_long_package_get(&data);
}

bambubus_package_type bambubus_run()
{
    bambubus_package_type stu = bambubus_package_type::none;

    static uint64_t last_hb_deadline = 0u;
    const uint64_t now = time_ticks64();

    int rx_len = 0;
    _bus_data_type t = _bus_data_type::none;
    uint8_t *buf = nullptr;

    {
        const uint32_t s = irq_save_wch();
        rx_len = bus_port_to_host.recv_data_len;
        t = bus_port_to_host.bus_package_type;
        buf = bus_port_to_host.bus_recv_data_ptr;
        irq_restore_wch(s);
    }

#if BMCU_MUTE_TEST
    {
        const uint32_t n32 = time_ticks32();
        // 计时从【注册成功那一刻】开始，而不是从上电开始
        if (!s_mute_init && have_registered)
        {
            s_mute_base = n32;
            s_mute_init = true;
        }
        // 注册成功后 120 秒，静默 30 秒（只做一次）
        if (s_mute_init && !s_mute_fired &&
            (uint32_t)(n32 - s_mute_base) >= ms_to_ticks32(120000u))
        {
            s_mute_until = n32 + ms_to_ticks32(30000u);
            s_mute_fired = true;
        }
        if (s_mute_fired && (int32_t)(n32 - s_mute_until) < 0)
        {
            const uint32_t sm = irq_save_wch();
            bus_port_to_host.recv_data_len = 0;
            bus_port_to_host.send_data_len = 0;
            irq_restore_wch(sm);
            return bambubus_package_type::none;
        }
    }
#endif

    // 诊断统计：只看状态跳变，不动注册流程与静默状态机
    {
        static bool s_diag_reg_seen  = false;

        const bool reg_now = have_registered;
        if (reg_now && !s_diag_reg_seen) bm_diag_note_registered();
        s_diag_reg_seen = reg_now;

    }

    // 静默窗口：屏蔽总线收发；到时软重启（状态机在 vendor_mute.cpp）
    switch (vendor_mute_poll())
    {
    case VENDOR_MUTE_ACTIVE:
    {
        const uint32_t sm = irq_save_wch();
        bus_port_to_host.recv_data_len = 0;
        bus_port_to_host.send_data_len = 0;
        irq_restore_wch(sm);
        return bambubus_package_type::none;
    }
    case VENDOR_MUTE_EXPIRED:
        // 静默结束：软重启 MCU
        // 实测：online_detect_reset() 只清数据，发现状态机不会重启，打印机不会重新接纳；
        //       而整机重启后打印机立刻重新发现。
        NVIC_SystemReset();
        break;
    default:
        break;
    }

    if (rx_len > 0 && t == _bus_data_type::bambubus)
    {
        bool consume_packet = false;

        if (buf != nullptr && rx_len <= 1280 && buf[0] == 0x3D)
        {
            const int len = rx_len;
            stu = get_packet_type(buf, len);

#if BMCU_AMS_AUTO
            const bool arrange_cmd =
                (stu == bambubus_package_type::online_detect) &&
                (len >= 9) && (buf[5] == 0x03u) && (buf[6] == 0xFFu);

            if (arrange_cmd && bus_port_to_host.send_data_len != 0)
                bus_port_to_host.send_data_len = 0;

            const bool auto_cmd_allowed =
                (stu == bambubus_package_type::online_detect);
            const bool auto_normal_ready = have_registered && !auto_arrange_wait;
#else
            const bool arrange_cmd = false;
            const bool auto_cmd_allowed = true;
            const bool auto_normal_ready = true;
#endif

            if (bus_port_to_host.send_data_len == 0 || arrange_cmd)
            {
                consume_packet = true;

                if (auto_cmd_allowed || auto_normal_ready)
                {
                    switch (stu)
                    {
                    case bambubus_package_type::filament_motion_short:
                        get_package_motion((bambubus_printer_motion_package_struct *)buf, len);
                        break;

                    case bambubus_package_type::filament_motion_long:
                        get_package_stu_motion((bambubus_printer_stu_motion_package_struct *)buf, len);
                        break;

                    case bambubus_package_type::online_detect:
                        get_package_online_detect(buf, len);
                        break;

                    case bambubus_package_type::mc_online:
                        get_package_long_packet_mc_online(buf, len);
                        break;

                    case bambubus_package_type::read_filament_info:
                        get_package_long_packet_filament(buf, len);
                        break;

                    case bambubus_package_type::version:
                        get_package_long_packet_version(buf, len);
                        break;

                    case bambubus_package_type::serial_number:
                        get_package_long_packet_serial_number(buf, len);
                        break;

                    case bambubus_package_type::vendor_mute:
                        get_package_vendor_mute(buf, len);
                        break;

                    case bambubus_package_type::diag_req:
                        get_package_diag_request(buf, len);
                        break;

                    case bambubus_package_type::cfg_write:
                        get_package_cfg_write(buf, len);
                        break;

                    case bambubus_package_type::set_filament_info:
                    {
                        const uint8_t b = buf[5];
                        const uint8_t ams_num = (b >> 4) & 0x0F;
                        const uint8_t fil = (b >> 0) & 0x0F;

                        get_package_set_filament(buf, len);

                        if (ams_num == bambubus_ams_num() && fil < 4)
                            ams_datas_set_need_to_save_filament(fil);
                        break;
                    }

                    case bambubus_package_type::set_filament_info_type2:
                        get_package_set_filament_type2(buf, len);
                        if (printer_data_long.datas[0] == bambubus_ams_num() && printer_data_long.datas[1] < 4)
                            ams_datas_set_need_to_save_filament(printer_data_long.datas[1]);
                        break;

                    default:
                        break;
                    }

                    if (bus_port_to_host.send_data_len != 0) delay_us(50u);
                }
            }
        }
        else if (bus_port_to_host.send_data_len == 0)
        {
            consume_packet = true;
        }

        if (consume_packet)
        {
            const uint32_t s = irq_save_wch();
            bus_port_to_host.release_packet();
            irq_restore_wch(s);
        }
    }

    uint64_t hb_deadline = 0u;
    {
        const uint32_t s = irq_save_wch();
        hb_deadline = bambubus_heartbeat_deadline;
        irq_restore_wch(s);
    }

    if (stu == bambubus_package_type::none && hb_deadline != last_hb_deadline)
    {
        last_hb_deadline = hb_deadline;
        if (hb_deadline > now)
            stu = bambubus_package_type::heartbeat;
    }

    if (now > hb_deadline)
        stu = bambubus_package_type::error;

    return stu;
}
