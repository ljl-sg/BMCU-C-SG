#include "runtime_cfg.h"

#include "Flash_saves.h"
#include "Motion_control.h" // AMS_RETRACT_LEN / BMCU_SOFT_LOAD / BMCU_P1S：编译期默认值来源

// 退料长度表（与 seq_no 的编码顺序一致）
static const float kRetractMm[4] = {0.20f, 0.50f, 0.70f, 0.90f};

#if !defined(BMCU_SOFT_LOAD)
#define BMCU_SOFT_LOAD 0
#endif
#if !defined(BMCU_P1S)
#define BMCU_P1S 0
#endif

static runtime_cfg_blob g_cfg;
static bool g_custom = false;

// 把编译期 AMS_RETRACT_LEN 换算成最近的档位 code
static uint8_t default_retract_code(void)
{
#ifdef AMS_RETRACT_LEN
    constexpr float r = AMS_RETRACT_LEN;
    if (r < 0.35f) return 0u;
    if (r < 0.60f) return 1u;
    if (r < 0.80f) return 2u;
    return 3u;
#else
    return 1u;
#endif
}

// 编译期档位宏 → 档位码
static uint8_t default_tier(void)
{
#if BMCU_SOFT_LOAD
    return RUNTIME_CFG_TIER_SOFT;
#elif BMCU_P1S
    return RUNTIME_CFG_TIER_HIGH;
#else
    return RUNTIME_CFG_TIER_STANDARD;
#endif
}

static void apply_defaults(void)
{
    g_cfg.magic = 0xA5u;
    g_cfg.retract_code = default_retract_code();
    g_cfg.tier = default_tier();
    for (uint8_t i = 0; i < sizeof(g_cfg.reserved); i++) g_cfg.reserved[i] = 0u;
    g_custom = false;
}

void runtime_cfg_init(void)
{
    runtime_cfg_blob blk{};
    if (flash_cfg_read(&blk, (uint16_t)sizeof(blk)) && blk.magic == 0xA5u &&
        blk.retract_code <= RUNTIME_CFG_RETRACT_MAX_CODE && blk.tier <= RUNTIME_CFG_TIER_MAX)
    {
        g_cfg = blk;
        g_custom = true;
        return;
    }

    apply_defaults();
}

float runtime_cfg_retract_mm(void)
{
    return kRetractMm[g_cfg.retract_code & 0x03u];
}

uint8_t runtime_cfg_retract_code(void)
{
    return (uint8_t)(g_cfg.retract_code & 0x03u);
}

uint8_t runtime_cfg_tier(void)
{
    return (uint8_t)(g_cfg.tier & 0x03u);
}

int runtime_cfg_write_retract_mm100(uint16_t mm100, bool persist)
{
    uint8_t code = 0xFFu;
    for (uint8_t i = 0; i <= RUNTIME_CFG_RETRACT_MAX_CODE; i++)
    {
        if ((uint16_t)(kRetractMm[i] * 100.0f + 0.5f) == mm100) { code = i; break; }
    }
    if (code == 0xFFu) return 2;

    g_cfg.magic = 0xA5u;
    g_cfg.retract_code = code;

    if (!persist) return 0;

    if (flash_cfg_write(&g_cfg, (uint16_t)sizeof(g_cfg)))
    {
        g_custom = true;
        return 0;
    }
    return 3;
}

int runtime_cfg_write_tier(uint8_t tier, bool persist)
{
    if (tier > RUNTIME_CFG_TIER_MAX) return 2;

    g_cfg.magic = 0xA5u;
    g_cfg.tier = tier;

    if (!persist) return 0;

    if (flash_cfg_write(&g_cfg, (uint16_t)sizeof(g_cfg)))
    {
        g_custom = true;
        return 0;
    }
    return 3;
}

bool runtime_cfg_restore_default(void)
{
    apply_defaults();
    return flash_cfg_clear();
}

bool runtime_cfg_is_custom(void)
{
    return g_custom;
}
