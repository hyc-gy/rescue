#ifndef MAIXCAM_H
#define MAIXCAM_H

#include "common.h"

/* 主控唯一默认队色：1蓝、2红，Grab任务也沿用此值。 */
#define MAIXCAM_TEAM_DEFAULT 1U

/* ===== 通信协议常量 ===== */
#define MAIXCAM_PROTOCOL_VERSION 3U      // 协议版本号，命令帧与结果帧都必须与它一致
#define MAIXCAM_RESULT_FRAME_SIZE 24U    // 视觉模块回传的结果帧长度（字节）
#define MAIXCAM_COMMAND_FRAME_SIZE 7U    // 主控下发的命令帧长度（字节）

/* 视觉工作模式mode：主控下发的任务，不是相机回传的目标类型type。
 * 识别任务为0、1、2、3、5、7、8、9；相机回报4请求停车，6停用。
 * mode=5按team选择己方整区/分界线，送物资还是伤员、推往哪半区由主控决定。
 * 蓝整区5、蓝分界线6、红整区7、红分界线8是下方MaixcamTargetType的值。 */
typedef enum {
    MAIXCAM_MODE_OBSERVE = 0,            // 观察普通物资、核心物资、伤员，排除危险物与区域
    MAIXCAM_MODE_NORMAL_MATERIAL = 1,    // 寻找绿色普通物资
    MAIXCAM_MODE_CORE_MATERIAL = 2,      // 寻找黑色核心物资
    MAIXCAM_MODE_PATIENT = 3,            // 寻找橙色伤员
    MAIXCAM_MODE_STOP = 4,              // 仅相机回报：停车保持，跳过普通丢失/模式9，等新正常结果恢复
    MAIXCAM_MODE_ZONE = 5,          // 寻找己方安全区，跟随整区/分界线
    MAIXCAM_MODE_RESCUE_TARGETS = 7,     // 首件送达后寻找普通物资、核心物资、伤员，排除危险物
    MAIXCAM_MODE_OPENING_GUIDE = 8,     // 开局：type3橙色只导航，type1合法绿色则请求模式1；不夹橙色
    MAIXCAM_MODE_CONFIRM_CARGO = 9       // 低头检查范围内物品数量，不输出跟随目标
} MaixcamMode;

/* 目标类型type：相机回传的当前参照/目标类别，与上方mode分别解释。 */
typedef enum {
    MAIXCAM_TARGET_NONE = 0,                  // 无目标
    MAIXCAM_TARGET_NORMAL_MATERIAL = 1,       // 普通物资
    MAIXCAM_TARGET_CORE_MATERIAL = 2,         // 核心物资
    MAIXCAM_TARGET_PATIENT = 3,               // 伤员
    MAIXCAM_TARGET_HAZARD = 4,                // 危险物
    /* 5—8按双方新约定表示实际参照，不再表示物资/伤员半区。 */
    MAIXCAM_TARGET_BLUE_ZONE = 5,        // 蓝色整体安全区
    MAIXCAM_TARGET_BLUE_ZONE_SPLIT = 6,  // 蓝色分界线
    MAIXCAM_TARGET_RED_ZONE = 7,         // 红色整体安全区
    MAIXCAM_TARGET_RED_ZONE_SPLIT = 8     // 红色分界线
} MaixcamTargetType;

/* 以下为完整导航业务定义；原24字节帧已用type=5—8携带当前参照框。
 * 模式5本帧有己方分界线即优先跟线，否则跟整区，两者都无则搜索；不累计确认帧。
 * 搜索状态未单独加入原帧；无当前参照时回传type=0、valid=0。 */
typedef enum {
    MAIXCAM_NAV_NOT_RETURNING_TO_BASE = 0,
    MAIXCAM_NAV_FOLLOW_ZONE,
    MAIXCAM_NAV_FOLLOW_SPLIT,
    MAIXCAM_NAV_HOLD_LAST_SPEED, /* 旧接口值保留；最新策略不输出此状态。 */
    MAIXCAM_NAV_SEARCH_ZONE
} MaixcamNavigationAction;

typedef enum {
    /* 内部参照沿用协议type值，避免将原来的1—4参照编号误当目标类型。 */
    MAIXCAM_REFERENCE_NONE = MAIXCAM_TARGET_NONE,
    MAIXCAM_REFERENCE_BLUE_ZONE = MAIXCAM_TARGET_BLUE_ZONE,
    MAIXCAM_REFERENCE_BLUE_SPLIT = MAIXCAM_TARGET_BLUE_ZONE_SPLIT,
    MAIXCAM_REFERENCE_RED_ZONE = MAIXCAM_TARGET_RED_ZONE,
    MAIXCAM_REFERENCE_RED_SPLIT = MAIXCAM_TARGET_RED_ZONE_SPLIT
} MaixcamReference;

/* 原结果帧的一次完整快照。frame_id是本机接收代数，不是新增线上字段。 */
typedef struct {
    struct Vision_Manager data;
    uint32_t frame_id;
} MaixcamObservation;

/* 完整导航观察。无当前框时坐标/分数必须清零，不能用旧框冒充新检测。
 * mode=5统一寻找己方安全区，reference表示实际跟随的整区/分界线。 */
typedef struct {
    uint8_t sequence, mode, team, action, reference, reference_visible;
    uint16_t x, y, w, h, hold_remaining_ms; /* hold_remaining_ms保留兼容，当前恒为0。 */
    uint8_t confidence, frame_valid;
    uint32_t updated_ms, frame_id;
} MaixcamNavigation;

void Maixcam_GetObservation(MaixcamObservation *out);
void Maixcam_GetNavigation(MaixcamNavigation *out);
/* 队友完成新导航协议解析后，每个有效新画面调用一次本函数。
 * 输入sequence/mode/team/action/reference/框/分数/剩余ms；本函数填接收时刻及frame_id。
 * 返回0表示业务字段不合法或重复帧，未发布；返回1表示已发布。
 * 该接口不是宣称现有24字节帧已经含有上述字段。 */
uint8_t Maixcam_PublishNavigation(const MaixcamNavigation *observation);

/* 兼容旧的调用代码：把原来的宏名映射到新的语义模式，
 * 这样 grab_task 等旧代码不用改就能继续编译运行 */
#define bolls_mode ((uint8_t)MAIXCAM_MODE_RESCUE_TARGETS)   // 旧找球入口 → 寻找三类可搬运物
#define confirm_mode ((uint8_t)MAIXCAM_MODE_CONFIRM_CARGO)  // 确认 → 确认夹持物
#define cross_mode ((uint8_t)MAIXCAM_MODE_OBSERVE)          // 新模型没有交叉线标签，退回观察模式
#define base_mode ((uint8_t)MAIXCAM_MODE_ZONE)         // 寻找己方安全区，按team跟随整区/分界线

void Maixcam_init(void);                                    // 初始化：清状态 + 开 DMA 空闲中断接收

/* 下发一条模式命令。mode=工作模式, team=队伍(1蓝/2红)。
 * 与上次相同且相机已新鲜回显时不重复；否则继续发送。返回1=成功/已回显，0=失败 */
uint8_t Maixcam_SendCommand(uint8_t mode, uint8_t team);

/* 设置队伍颜色。若之前已发过命令，会用新队伍重发一次当前模式 */
uint8_t Maixcam_SetTeam(uint8_t team);

/* 兼容旧接口：用当前队伍下发模式命令（忽略返回值） */
void Set_Vision_Mode(uint8_t mode);

/* 判断视觉数据是否新鲜：收到过有效帧，且距上次更新不超过 timeout_ms 毫秒 */
uint8_t Maixcam_IsFresh(uint32_t timeout_ms);

/* UART5 空闲中断处理（配合 DMA 收包），由 stm32h7xx_it.c 调用 */
void maixcam_uart_irq_handler(void);

#endif
