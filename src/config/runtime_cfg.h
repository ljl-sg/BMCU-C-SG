#pragma once
#include <stdint.h>

// ============================================================================
// 运行时配置（免刷写改参数）
//
// 背景：上游为每种参数组合编一个固件（档位×槽位×退料长度…），上百个 bin。
// 本模块把「退料长度」和「档位」从编译期宏改成运行时配置，存 Flash、掉电保持。
//
// 改配置的通道：总线命令 0x04A3（哨兵 → BMCU），见 bambu_bus_ams.cpp。
//   · 优先级：Flash 配置 > 编译期默认值（AMS_RETRACT_LEN / BMCU_SOFT_LOAD / BMCU_P1S）
//   · Flash 无有效配置时完全等同老固件行为
//   · 改完立即生效（不用重启）；序列号在下次注册时才更新
//
// 槽位 / AUTOLOAD / RGB 仍由编译期决定（牵涉注册流程与灯效，留待下一阶段）。
// ============================================================================

// 退料长度档位（与 seq_no 的 2 bit 编码一致）
//   code 0 = 0.20 mm, 1 = 0.50 mm, 2 = 0.70 mm, 3 = 0.90 mm
#define RUNTIME_CFG_RETRACT_MAX_CODE 3u

// 档位（与 seq_no 的档位码一致）
//   0 = soft_load（送料轻柔）, 1 = standard（A1/P2S）, 2 = high_force（P1S）
#define RUNTIME_CFG_TIER_SOFT     0u
#define RUNTIME_CFG_TIER_STANDARD 1u
#define RUNTIME_CFG_TIER_HIGH     2u
#define RUNTIME_CFG_TIER_MAX      2u

typedef struct
{
    uint8_t magic;        // 0xA5 表示已初始化
    uint8_t retract_code; // 0..3
    uint8_t tier;         // 0..2
    uint8_t reserved[5];
} runtime_cfg_blob;

// 启动时调用（flash_saves_init 之后）：读 Flash，无效则用编译期默认值
void runtime_cfg_init(void);

// 当前生效的退料长度（mm）/ 2 bit 编码（给序列号用）
float runtime_cfg_retract_mm(void);
uint8_t runtime_cfg_retract_code(void);

// 当前档位（0/1/2）
uint8_t runtime_cfg_tier(void);

// 按 0.01mm 写退料长度（20/50/70/90）
//   返回 0 = ok，2 = 参数非法，3 = Flash 写失败（内存里已生效）
int runtime_cfg_write_retract_mm100(uint16_t mm100, bool persist);

// 写档位（0/1/2）；返回值同上
int runtime_cfg_write_tier(uint8_t tier, bool persist);

// 恢复编译期默认值（清除 Flash 配置）
bool runtime_cfg_restore_default(void);

// 当前配置是否来自 Flash（true）还是编译期默认（false）
bool runtime_cfg_is_custom(void);
