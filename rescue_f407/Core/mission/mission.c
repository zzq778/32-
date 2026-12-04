#include "mission.h"
#include "local_odom.h"
#include "motion_ctrl.h"
#include "vision_view.h"
#include <math.h>
#include <string.h>

#define DEG2RAD (LOCAL_ODOM_PI / 180.0f)

/* 8 个官方出生位姿（沿用实车基线，仅用于计算开局进场相对转角与相对距离） */
typedef struct {
    float x_mm;
    float y_mm;
    float theta_rad;
} StartPose;

static const StartPose k_starts[MISSION_START_POSE_COUNT] = {
    {-1270.3f,  1301.5f,  0.0f},
    {-1301.5f,  1270.3f, -LOCAL_ODOM_PI * 0.5f},
    { 1270.3f,  1301.5f,  LOCAL_ODOM_PI},
    { 1301.5f,  1270.3f, -LOCAL_ODOM_PI * 0.5f},
    {-1270.3f, -1301.5f,  0.0f},
    {-1301.5f, -1270.3f,  LOCAL_ODOM_PI * 0.5f},
    { 1270.3f, -1301.5f,  LOCAL_ODOM_PI},
    { 1301.5f, -1270.3f,  LOCAL_ODOM_PI * 0.5f}
};

#define SPREAD_START_DIAG_MM 424.26407f

/* 动作速度与几何参数（车头到轮轴 76mm，围爪闭合目标物块距轮轴 100mm） */
#define BOOT_APPROACH_SPEED_MM_S   400.0f
#define BOOT_SWEEP_FWD_MM          700.0f
#define BOOT_SWEEP_FWD_SPEED_MM_S  800.0f
#define BOOT_SWEEP_BACK_MM         600.0f
#define BOOT_SWEEP_BACK_SPEED_MM_S 600.0f
#define BOOT_SWEEP_TURN_RATE       3.0f
#define BOOT_SWEEP_TURN_GAIN       3.0f

#define SEARCH_SPIN_RATE           1.2f
#define SEARCH_RELOCATE_MM         450.0f
#define SEARCH_RELOCATE_SPEED      320.0f

#define CAPTURE_TARGET_X_MM        144.0f  /* 闭合正六边形围爪中心(车头76 + 边长68) */
#define CAPTURE_X_TOL_MM            20.0f
#define CAPTURE_Y_TOL_MM            24.0f
#define CAPTURE_MAX_SPEED_MM_S     460.0f
#define CAPTURE_LOST_MS            450U
#define CAPTURE_SETTLE_MS          260U    /* 吃掉 70ms 视觉延迟 + BlockTracker 2 帧确认 */
#define CAPTURE_REJECT_BACK_MM     220.0f
#define CAPTURE_REJECT_TURN_RAD    (110.0f * DEG2RAD)
#define CAPTURE_REJECT_ESCAPE_MM   320.0f
#define REJECT_BAN_DURATION_MS     8000U   /* 拒抓扇区 8 秒拉黑，杜绝原地死磕同一个群 */

/* 局中安全推散参数（连续拒抓 >= 2 次触发；若正对安全区则先侧翼绕开再拆群） */
#define MID_SCATTER_TRIGGER_REJECTS 2U
#define MID_SCATTER_BACK_MM        120.0f
#define MID_SCATTER_FWD_MM         400.0f
#define MID_SCATTER_FWD_SPEED      650.0f
#define MID_SCATTER_RETREAT_MM     380.0f

#define RETURN_SCAN_RATE           1.5f
#define RETURN_RAND_MOVE_MM        200.0f
#define RETURN_RAND_MOVE_SPEED     280.0f
#define RETURN_PRE_OFFSET_MM       380.0f
#define RETURN_MAX_SPEED_MM_S      500.0f
#define RETURN_LOST_MS             500U
#define RETURN_AVOID_TURN_RAD      (55.0f * DEG2RAD)
#define RETURN_AVOID_FWD_MM        340.0f

/* 投放停靠：轮轴停在子区中心前 215mm（轮轴在区外 65mm，六边形中心物块落入子区内 79mm，
 * 爪尖在子区中心不撞后墙，开爪外展 ±102mm 距中央隔板和侧围栏各留 48mm 余量）。 */
#define DELIVER_AXLE_STOP_FROM_CENTER_MM 215.0f
#define DELIVER_INSERT_SPEED_MM_S        260.0f
#define DELIVER_REVERSE_MM               300.0f
#define DELIVER_REVERSE_SPEED_MM_S       260.0f

#define UNSTICK_BACK_MM            200.0f
#define UNSTICK_TURN_RAD           (75.0f * DEG2RAD)

typedef enum {
    BOOT_CALIBRATE = 0,
    BOOT_FACE_APPROACH,
    BOOT_APPROACH,
    BOOT_CLAW_CLOSE,
    BOOT_FACE_CENTER,
    BOOT_SWEEP_FWD,
    BOOT_SWEEP_RIGHT,
    BOOT_SWEEP_LEFT,
    BOOT_SWEEP_RESTORE,
    BOOT_CLAW_OPEN,
    BOOT_SWEEP_BACK
} BootSub;

typedef enum {
    SEARCH_ENSURE_OPEN = 0,
    SEARCH_SPIN,
    SEARCH_RELOCATE
} SearchSub;

typedef enum {
    APP_PURSUE = 0,
    APP_CHECK_POCKET,
    APP_CLAW_CLOSE,
    APP_REJECT_BACK,
    APP_REJECT_TURN,
    APP_REJECT_ESCAPE,
    APP_SCAT_BACK,
    APP_SCAT_CLOSE,
    APP_SCAT_FWD,
    APP_SCAT_SWEEP_R,
    APP_SCAT_SWEEP_L,
    APP_SCAT_OPEN,
    APP_SCAT_RETREAT
} ApproachSub;

typedef enum {
    RET_TURN_MEMORY = 0,
    RET_SCAN_3TURNS,
    RET_RAND_TURN,
    RET_RAND_MOVE,
    RET_TRACK_PRE,
    RET_AVOID_TURN,
    RET_AVOID_FWD,
    RET_ABORT_OPEN,
    RET_ABORT_BACK,
    RET_ABORT_TURN
} ReturnSub;

typedef enum {
    DEL_ALIGN = 0,
    DEL_INSERT,
    DEL_OPEN_CLAW,
    DEL_REVERSE,
    DEL_TURN_OUT
} DeliverSub;

typedef enum {
    UNS_OPEN_IF_EMPTY = 0,
    UNS_BACK,
    UNS_TURN
} UnstickSub;

uint8_t g_mission_start_pose_id = MISSION_DEFAULT_START_POSE_ID;
MissionStatus g_mission_status;

static struct {
    MissionStateId state;
    uint8_t sub;
    uint8_t entered;
    uint8_t claw_cmd_sent;
    uint32_t sub_ms;

    /* 开局 8 出生点算出的纯相对动作量 */
    float boot_face_rad;
    float boot_approach_mm;
    float boot_center_rad;

    /* 任务状态 */
    uint8_t unlocked;
    uint8_t holding_cargo;
    CargoMode cargo_mode;
    uint8_t cargo_has_green;
    uint8_t target_type;

    /* 视觉追踪缓存（车体系相对坐标） */
    float track_x_mm;
    float track_y_mm;
    uint32_t last_seen_ms;
    uint32_t last_frame_gen;

    /* 回家绕蓝块 & 随机方向 PRNG & 局中推散/拒抓扇区拉黑 */
    int8_t avoid_dir;
    uint32_t last_avoid_ms;
    uint8_t consec_rejects;
    uint8_t approach_hazard_hits;
    uint8_t ban_active;
    float ban_imu_yaw;
    uint32_t ban_until_ms;
    uint32_t rng_state;
    int8_t unstick_dir;

    /* 投放推入定距 */
    float deliver_push_mm;
} m;

static float clampf(float v, float lim)
{
    return fmaxf(-lim, fminf(v, lim));
}

static uint32_t next_rng(uint32_t now_ms)
{
    uint32_t x = m.rng_state ^ (now_ms * 2654435761U);
    if (x == 0U) x = 0x13579BDFU;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    m.rng_state = x;
    return x;
}

static void set_state(MissionStateId st, uint8_t sub, uint32_t now_ms)
{
    m.state = st;
    m.sub = sub;
    m.entered = 1U;
    m.claw_cmd_sent = 0U;
    m.sub_ms = now_ms;
}

static void sync_status(uint32_t now_ms)
{
    g_mission_status.magic = MISSION_STATUS_MAGIC;
    g_mission_status.state = (uint32_t)m.state;
    g_mission_status.substate = (uint32_t)m.sub;
    g_mission_status.now_ms = now_ms;
    g_mission_status.unlocked = m.unlocked;
    g_mission_status.holding_cargo = m.holding_cargo;
    g_mission_status.cargo_mode = (uint32_t)m.cargo_mode;
    g_mission_status.target_type = m.target_type;
}

void Mission_SetStartPoseId(uint8_t pose_id)
{
    if (pose_id >= 1U && pose_id <= MISSION_START_POSE_COUNT) {
        g_mission_start_pose_id = pose_id;
    }
}

uint8_t Mission_GetStartPoseId(void)
{
    return g_mission_start_pose_id;
}

void Mission_Init(uint32_t now_ms)
{
    memset(&m, 0, sizeof m);
    memset(&g_mission_status, 0, sizeof g_mission_status);

    uint8_t id = g_mission_start_pose_id;
    if (id < 1U || id > MISSION_START_POSE_COUNT) {
        id = MISSION_DEFAULT_START_POSE_ID;
        g_mission_start_pose_id = id;
    }
    const StartPose sp = k_starts[id - 1U];
    const float px = copysignf(SPREAD_START_DIAG_MM, sp.x_mm);
    const float py = copysignf(SPREAD_START_DIAG_MM, sp.y_mm);
    const float approach_heading = atan2f(py - sp.y_mm, px - sp.x_mm);
    const float center_heading = atan2f(-py, -px);

    m.boot_face_rad = LocalOdom_WrapAngle(approach_heading - sp.theta_rad);
    m.boot_approach_mm = hypotf(px - sp.x_mm, py - sp.y_mm);
    m.boot_center_rad = LocalOdom_WrapAngle(center_heading - approach_heading);

    m.target_type = 0xFFU;
    m.unstick_dir = 1;
    m.rng_state = 0x2468ACE1U ^ (uint32_t)(id * 1103515245U);
    set_state(MISSION_BOOT_OPEN, BOOT_CALIBRATE, now_ms);
    sync_status(now_ms);
}

uint8_t Mission_IsCalibrating(void)
{
    return (uint8_t)(m.state == MISSION_BOOT_OPEN &&
                     m.sub == BOOT_CALIBRATE &&
                     MotionCtrl_ClawIsOpen());
}

const MissionStatus *Mission_GetStatus(void)
{
    return &g_mission_status;
}

static void enter_unstick(uint32_t now_ms)
{
    MotionCtrl_Stop(now_ms);
    g_mission_status.unstick_count++;
    m.unstick_dir = (int8_t)(-m.unstick_dir);
    set_state(MISSION_UNSTICK,
              (!m.holding_cargo && !MotionCtrl_ClawIsOpen())
                  ? (uint8_t)UNS_OPEN_IF_EMPTY
                  : (uint8_t)UNS_BACK,
              now_ms);
}

static void step_boot_open(uint32_t now_ms, MotionCtrlResult res)
{
    /* S_BOOT_OPEN 全程 detect_stall=0，不考虑堵转。 */
    switch ((BootSub)m.sub) {
    case BOOT_CALIBRATE:
        if (MotionCtrl_ClawIsOpen() && LocalOdom_Calibrated()) {
            set_state(MISSION_BOOT_OPEN, BOOT_FACE_APPROACH, now_ms);
        }
        break;

    case BOOT_FACE_APPROACH:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(m.boot_face_rad, 1.5f, 2.5f, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_APPROACH, now_ms);
        }
        break;

    case BOOT_APPROACH:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(m.boot_approach_mm, BOOT_APPROACH_SPEED_MM_S, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_CLAW_CLOSE, now_ms);
        }
        break;

    case BOOT_CLAW_CLOSE:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_CLOSE, now_ms)) {
                m.claw_cmd_sent = 1U;
            }
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_FACE_CENTER, now_ms);
        }
        break;

    case BOOT_FACE_CENTER:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(m.boot_center_rad, 1.5f, 2.5f, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_SWEEP_FWD, now_ms);
        }
        break;

    case BOOT_SWEEP_FWD:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(BOOT_SWEEP_FWD_MM, BOOT_SWEEP_FWD_SPEED_MM_S, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_SWEEP_RIGHT, now_ms);
        }
        break;

    case BOOT_SWEEP_RIGHT:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(-75.0f * DEG2RAD, 3.4f,
                            BOOT_SWEEP_TURN_GAIN, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_SWEEP_LEFT, now_ms);
        }
        break;

    case BOOT_SWEEP_LEFT:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(145.0f * DEG2RAD, 3.4f,
                            BOOT_SWEEP_TURN_GAIN, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_SWEEP_RESTORE, now_ms);
        }
        break;

    case BOOT_SWEEP_RESTORE:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(-70.0f * DEG2RAD, 3.4f,
                            BOOT_SWEEP_TURN_GAIN, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_CLAW_OPEN, now_ms);
        }
        break;

    case BOOT_CLAW_OPEN:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) {
                m.claw_cmd_sent = 1U;
            }
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_BOOT_OPEN, BOOT_SWEEP_BACK, now_ms);
        }
        break;

    case BOOT_SWEEP_BACK:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-BOOT_SWEEP_BACK_MM, BOOT_SWEEP_BACK_SPEED_MM_S, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        }
        break;

    default:
        set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        break;
    }
}

static void step_search(uint32_t now_ms, const CommVisionFrame *frame,
                        MotionCtrlResult res)
{
    if (m.sub == SEARCH_ENSURE_OPEN) {
        if (MotionCtrl_ClawIsOpen()) {
            set_state(MISSION_SEARCH, SEARCH_SPIN, now_ms);
        } else if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) m.claw_cmd_sent = 1U;
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_SEARCH, SEARCH_SPIN, now_ms);
        }
        return;
    }

    /* 扫描或换位途中一旦发现合法高分孤立块，立刻锁定进入逼近；
     * 若刚拒抓某物块群，8 秒内自动屏蔽该 IMU 扇区，强迫优先抓其他方向孤立块。 */
    if (m.ban_active && (int32_t)(now_ms - m.ban_until_ms) >= 0) {
        m.ban_active = 0U;
    }
    if (frame) {
        VisionBlock blk;
        float ban_rel = m.ban_active
            ? LocalOdom_WrapAngle(m.ban_imu_yaw - LocalOdom_Get().yaw_rad)
            : 0.0f;
        if (VisionView_SelectBlockEx(frame, m.unlocked, m.ban_active, ban_rel, &blk)) {
            MotionCtrl_Stop(now_ms);
            m.target_type = blk.type;
            m.track_x_mm = blk.x_mm;
            m.track_y_mm = blk.y_mm;
            m.last_seen_ms = now_ms;
            m.last_frame_gen = frame->generation;
            m.approach_hazard_hits = 0U;
            set_state(MISSION_APPROACH, APP_PURSUE, now_ms);
            return;
        }
    }

    if (m.sub == SEARCH_SPIN) {
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(2.0f * LOCAL_ODOM_PI, SEARCH_SPIN_RATE, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_SEARCH, SEARCH_RELOCATE, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
    } else if (m.sub == SEARCH_RELOCATE) {
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(SEARCH_RELOCATE_MM, SEARCH_RELOCATE_SPEED, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_SEARCH, SEARCH_SPIN, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
    }
}

/* 判断当前朝向是否安全执行局中推散（绝不朝己方或对方安全区方向推散蓝块）。 */
static uint8_t mid_scatter_heading_safe(const CommVisionFrame *frame, uint32_t now_ms)
{
    VisionZone zn;
    if (frame) {
        if (VisionView_FindZone(frame, 4U, 0.0f, &zn) && zn.range_mm < 900.0f) return 0U;
        if (VisionView_FindZone(frame, 5U, 0.0f, &zn) && zn.range_mm < 900.0f) return 0U;
    }
    float home_turn = 0.0f;
    if (LocalOdom_GetHomeTurn(&home_turn, now_ms)) {
        float a = fabsf(home_turn);
        /* 距离己方安全区方向 < 42° 或距离对方安全区方向(反向180°) < 42° 时禁推 */
        if (a < 42.0f * DEG2RAD || fabsf(LOCAL_ODOM_PI - a) < 42.0f * DEG2RAD) {
            return 0U;
        }
    }
    return 1U;
}

static void handle_approach_reject(const CommVisionFrame *frame, uint32_t now_ms)
{
    MotionCtrl_Stop(now_ms);
    g_mission_status.pocket_reject_count++;
    m.consec_rejects++;
    m.approach_hazard_hits = 0U;
    /* 记录当前拒抓群的 IMU 方向并拉黑 8 秒，避免退后自转又立刻锁定同一群 */
    m.ban_imu_yaw = LocalOdom_Get().yaw_rad;
    m.ban_until_ms = now_ms + REJECT_BAN_DURATION_MS;
    m.ban_active = 1U;

    if (m.consec_rejects >= MID_SCATTER_TRIGGER_REJECTS &&
        mid_scatter_heading_safe(frame, now_ms)) {
        m.consec_rejects = 0U;
        m.ban_active = 0U; /* 拆散后立即允许重扫 */
        set_state(MISSION_APPROACH, APP_SCAT_BACK, now_ms);
    } else {
        set_state(MISSION_APPROACH, APP_REJECT_BACK, now_ms);
    }
}

static void step_approach(uint32_t now_ms, const CommVisionFrame *frame,
                          MotionCtrlResult res)
{
    switch ((ApproachSub)m.sub) {
    case APP_PURSUE:
        if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
            return;
        }
        if (frame && frame->generation != m.last_frame_gen) {
            m.last_frame_gen = frame->generation;
            VisionBlock blk;
            if (VisionView_TrackBlock(frame, m.target_type, m.track_x_mm,
                                      m.track_y_mm, &blk)) {
                m.track_x_mm = blk.x_mm;
                m.track_y_mm = blk.y_mm;
                m.last_seen_ms = now_ms;

                /* 逼近中清晰视野区(x∈[175,420]mm)提前拦截前方/包络内蓝块或违规块，
                 * 防止蓝块滑出相机底边盲区后在 APP_CHECK_POCKET 漏检被扣入爪内！ */
                if (blk.x_mm >= 175.0f && blk.x_mm <= 420.0f) {
                    PocketCheckResult hz = VisionView_CheckApproachHazard(
                        frame, m.target_type, blk.x_mm, blk.y_mm, m.unlocked);
                    if (hz != POCKET_OK) {
                        m.approach_hazard_hits++;
                        if (m.approach_hazard_hits >= 2U) {
                            handle_approach_reject(frame, now_ms);
                            return;
                        }
                    } else if (m.approach_hazard_hits > 0U) {
                        m.approach_hazard_hits--;
                    }
                }

                if (fabsf(blk.x_mm - CAPTURE_TARGET_X_MM) <= CAPTURE_X_TOL_MM &&
                    fabsf(blk.y_mm) <= CAPTURE_Y_TOL_MM) {
                    MotionCtrl_Stop(now_ms);
                    set_state(MISSION_APPROACH, APP_CHECK_POCKET, now_ms);
                    return;
                }
            }
        }
        if ((uint32_t)(now_ms - m.last_seen_ms) > CAPTURE_LOST_MS) {
            MotionCtrl_Stop(now_ms);
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
            return;
        }
        {
            /* 16FPS 连续速度平滑逼近 + IMU 角速度阻尼补偿 70ms 延迟，远距高速近距稳停。 */
            LocalOdomState o = LocalOdom_Get();
            float err_x = m.track_x_mm - CAPTURE_TARGET_X_MM;
            float bearing = atan2f(m.track_y_mm, fmaxf(m.track_x_mm, 50.0f));
            float omega = clampf(bearing * 2.2f - o.omega_rad_s * 0.14f, 1.9f);
            float v = 0.0f;
            if (fabsf(bearing) < 0.40f) {
                float spd_cap = (m.track_x_mm > 340.0f) ? CAPTURE_MAX_SPEED_MM_S : 220.0f;
                v = clampf(err_x * 1.4f, spd_cap);
                if (err_x > 14.0f && v < 85.0f) v = 85.0f;
                if (err_x < -14.0f && v > -85.0f) v = -85.0f;
                v *= cosf(bearing);
            }
            MotionCtrl_Vel(v, omega, 1U, now_ms);
        }
        break;

    case APP_CHECK_POCKET:
        if ((uint32_t)(now_ms - m.sub_ms) < CAPTURE_SETTLE_MS) return;
        if (!frame) return;
        if ((int32_t)(frame->rx_ms - m.sub_ms) < (int32_t)(CAPTURE_SETTLE_MS - 40U)) {
            return;
        }
        {
            uint8_t cnt = 0U;
            PocketCheckResult pk = VisionView_CheckClawPocket(
                frame, m.target_type, m.unlocked, &cnt);
            if (pk != POCKET_OK) {
                handle_approach_reject(frame, now_ms);
            } else {
                m.consec_rejects = 0U;
                m.ban_active = 0U;
                set_state(MISSION_APPROACH, APP_CLAW_CLOSE, now_ms);
            }
        }
        break;

    case APP_CLAW_CLOSE:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_CLOSE, now_ms)) {
                m.claw_cmd_sent = 1U;
            }
        } else if (res == MCTRL_DONE) {
            m.holding_cargo = 1U;
            m.cargo_mode = (m.target_type == 2U) ? CARGO_CASUALTY : CARGO_SUPPLY;
            m.cargo_has_green = (uint8_t)(m.target_type == 0U);
            g_mission_status.capture_count++;
            set_state(MISSION_RETURN, RET_TURN_MEMORY, now_ms);
        }
        break;

    case APP_REJECT_BACK:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-CAPTURE_REJECT_BACK_MM, 220.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_REJECT_TURN, now_ms);
        }
        break;

    case APP_REJECT_TURN:
        if (m.entered) {
            m.entered = 0U;
            m.unstick_dir = (int8_t)(-m.unstick_dir);
            MotionCtrl_Turn((float)m.unstick_dir * CAPTURE_REJECT_TURN_RAD,
                            2.0f, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_REJECT_ESCAPE, now_ms);
        }
        break;

    case APP_REJECT_ESCAPE:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(CAPTURE_REJECT_ESCAPE_MM, 280.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        }
        break;

    /* 局中安全推散：微退 -> 闭爪 -> 短距冲散 -> 左右扫动 -> 开爪 -> 后退返搜 */
    case APP_SCAT_BACK:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-MID_SCATTER_BACK_MM, 260.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_SCAT_CLOSE, now_ms);
        }
        break;

    case APP_SCAT_CLOSE:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_CLOSE, now_ms)) m.claw_cmd_sent = 1U;
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_APPROACH, APP_SCAT_FWD, now_ms);
        }
        break;

    case APP_SCAT_FWD:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(MID_SCATTER_FWD_MM, MID_SCATTER_FWD_SPEED, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_APPROACH, APP_SCAT_SWEEP_R, now_ms);
        } else if (res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_SCAT_OPEN, now_ms);
        }
        break;

    case APP_SCAT_SWEEP_R:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(-65.0f * DEG2RAD, 3.4f,
                            BOOT_SWEEP_TURN_GAIN, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_APPROACH, APP_SCAT_SWEEP_L, now_ms);
        } else if (res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_SCAT_OPEN, now_ms);
        }
        break;

    case APP_SCAT_SWEEP_L:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(125.0f * DEG2RAD, 3.4f,
                            BOOT_SWEEP_TURN_GAIN, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_APPROACH, APP_SCAT_OPEN, now_ms);
        }
        break;

    case APP_SCAT_OPEN:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) m.claw_cmd_sent = 1U;
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_APPROACH, APP_SCAT_RETREAT, now_ms);
        }
        break;

    case APP_SCAT_RETREAT:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-MID_SCATTER_RETREAT_MM, 500.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        }
        break;
    }
}

static void abort_blue_in_claw(uint32_t now_ms)
{
    MotionCtrl_Stop(now_ms);
    m.holding_cargo = 0U;
    m.cargo_mode = CARGO_NONE;
    m.cargo_has_green = 0U;
    m.target_type = 0xFFU;
    g_mission_status.pocket_reject_count++;
    set_state(MISSION_RETURN, RET_ABORT_OPEN, now_ms);
}

static void step_return(uint32_t now_ms, const CommVisionFrame *frame,
                        MotionCtrlResult res)
{
    /* 回家途中任意帧发现蓝块在闭合围爪内，立刻急停开爪弃货，严禁带进安全区！ */
    if (m.sub < (uint8_t)RET_ABORT_OPEN && frame && VisionView_BlueInClaw(frame)) {
        abort_blue_in_claw(now_ms);
        return;
    }

    const uint8_t want_zone = (m.cargo_mode == CARGO_CASUALTY) ? 5U : 4U;
    VisionZone zn;
    uint8_t has_zone = (uint8_t)(m.sub < (uint8_t)RET_ABORT_OPEN && frame &&
        VisionView_FindZone(frame, want_zone, RETURN_PRE_OFFSET_MM, &zn));

    /* 找区各子态下，只要己方目标子区入画立刻停转切入平滑追踪。 */
    if (has_zone && m.sub != RET_TRACK_PRE &&
        m.sub != RET_AVOID_TURN && m.sub != RET_AVOID_FWD) {
        MotionCtrl_Stop(now_ms);
        m.track_x_mm = zn.pre_x_mm;
        m.track_y_mm = zn.pre_y_mm;
        m.last_seen_ms = now_ms;
        set_state(MISSION_RETURN, RET_TRACK_PRE, now_ms);
        return;
    }

    switch ((ReturnSub)m.sub) {
    case RET_TURN_MEMORY: {
        if (m.entered) {
            m.entered = 0U;
            float home_turn = 0.0f;
            if (LocalOdom_GetHomeTurn(&home_turn, now_ms) && fabsf(home_turn) > 0.15f) {
                MotionCtrl_Turn(home_turn, 2.2f, 2.5f, 1U, now_ms);
            } else {
                set_state(MISSION_RETURN, RET_SCAN_3TURNS, now_ms);
            }
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_SCAN_3TURNS, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;
    }

    case RET_SCAN_3TURNS:
        /* 原地 360° 扫描 3 圈；3 圈仍未见则随机方向移动 200mm 再找。 */
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(6.0f * LOCAL_ODOM_PI, RETURN_SCAN_RATE, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_RAND_TURN, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;

    case RET_RAND_TURN:
        if (m.entered) {
            m.entered = 0U;
            uint32_t r = next_rng(now_ms);
            float deg = 30.0f + (float)(r % 300U); /* [30°, 330°) 伪随机方向 */
            float rad = LocalOdom_WrapAngle(deg * DEG2RAD);
            MotionCtrl_Turn(rad, 2.0f, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_RAND_MOVE, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;

    case RET_RAND_MOVE:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(RETURN_RAND_MOVE_MM, RETURN_RAND_MOVE_SPEED, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_SCAN_3TURNS, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;

    case RET_TRACK_PRE:
        if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
            return;
        }
        if (has_zone) {
            m.last_seen_ms = now_ms;
            /* 回家直行途中防正前方顶蓝块/未解锁黑橙/伤员异类块进安全区 */
            int8_t avoid = VisionView_FrontObstacleAvoid(
                frame, m.unlocked, (uint8_t)(m.cargo_mode == CARGO_CASUALTY));
            if (avoid != 0 && zn.range_mm > 460.0f) {
                MotionCtrl_Stop(now_ms);
                if (m.last_avoid_ms == 0U || (uint32_t)(now_ms - m.last_avoid_ms) > 3000U) {
                    m.avoid_dir = avoid;
                }
                m.last_avoid_ms = now_ms;
                g_mission_status.blue_avoid_count++;
                set_state(MISSION_RETURN, RET_AVOID_TURN, now_ms);
                return;
            }

            float pre_dist = hypotf(zn.pre_x_mm, zn.pre_y_mm);
            if (pre_dist <= 95.0f ||
                (zn.range_mm <= 460.0f && fabsf(zn.bearing_rad) <= 0.30f &&
                 fabsf(zn.yaw_rad) <= 0.40f)) {
                MotionCtrl_Stop(now_ms);
                set_state(MISSION_DELIVER, DEL_ALIGN, now_ms);
                return;
            }

            /* 选定引导点 + IMU 角速度阻尼补偿 70ms 视觉延迟 */
            LocalOdomState o = LocalOdom_Get();
            float gx = zn.pre_x_mm;
            float gy = zn.pre_y_mm;
            if (gx < 40.0f && fabsf(zn.yaw_rad) < 0.45f) {
                gx = zn.x_mm;
                gy = zn.y_mm;
            }
            float gdist = hypotf(gx, gy);
            float bearing = atan2f(gy, gx);
            float omega = clampf(bearing * 2.1f - o.omega_rad_s * 0.14f, 1.9f);
            float v = 0.0f;
            if (fabsf(bearing) < 0.50f) {
                v = clampf(gdist * 0.95f, RETURN_MAX_SPEED_MM_S);
                if (v < 120.0f) v = 120.0f;
                v *= cosf(bearing);
            }
            MotionCtrl_Vel(v, omega, 1U, now_ms);
        } else if ((uint32_t)(now_ms - m.last_seen_ms) > RETURN_LOST_MS) {
            MotionCtrl_Stop(now_ms);
            set_state(MISSION_RETURN, RET_TURN_MEMORY, now_ms);
        }
        break;

    case RET_AVOID_TURN:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn((float)m.avoid_dir * RETURN_AVOID_TURN_RAD,
                            2.0f, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_AVOID_FWD, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;

    case RET_AVOID_FWD:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(RETURN_AVOID_FWD_MM, 260.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_TURN_MEMORY, now_ms);
        } else if (res == MCTRL_STALLED) {
            enter_unstick(now_ms);
        }
        break;

    /* 爪内蓝块紧急弃货序列：开爪 -> 倒退250mm -> 转向95° -> 回搜索 */
    case RET_ABORT_OPEN:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) m.claw_cmd_sent = 1U;
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_RETURN, RET_ABORT_BACK, now_ms);
        }
        break;

    case RET_ABORT_BACK:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-250.0f, 260.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_RETURN, RET_ABORT_TURN, now_ms);
        }
        break;

    case RET_ABORT_TURN:
        if (m.entered) {
            m.entered = 0U;
            m.unstick_dir = (int8_t)(-m.unstick_dir);
            MotionCtrl_Turn((float)m.unstick_dir * (95.0f * DEG2RAD),
                            2.0f, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        }
        break;
    }
}

static void step_deliver(uint32_t now_ms, const CommVisionFrame *frame,
                         MotionCtrlResult res)
{
    /* 投放前/推入中若任意帧看到爪内混入蓝块，立刻急停开爪弃货！ */
    if ((m.sub == DEL_ALIGN || m.sub == DEL_INSERT) &&
        frame && VisionView_BlueInClaw(frame)) {
        abort_blue_in_claw(now_ms);
        return;
    }

    /* S_DELIVER 不考虑投放受阻与堵转（detect_stall = 0）。 */
    const uint8_t want_zone = (m.cargo_mode == CARGO_CASUALTY) ? 5U : 4U;

    switch ((DeliverSub)m.sub) {
    case DEL_ALIGN: {
        VisionZone zn;
        if (frame && VisionView_FindZone(frame, want_zone, 0.0f, &zn)) {
            float bearing = atan2f(zn.y_mm, fmaxf(zn.x_mm, 60.0f));
            if (fabsf(zn.y_mm) <= 25.0f && fabsf(bearing) <= 0.08f &&
                zn.x_mm <= 460.0f) {
                MotionCtrl_Stop(now_ms);
                m.deliver_push_mm = zn.x_mm - DELIVER_AXLE_STOP_FROM_CENTER_MM;
                if (m.deliver_push_mm < 20.0f) m.deliver_push_mm = 20.0f;
                if (m.deliver_push_mm > 340.0f) m.deliver_push_mm = 340.0f;
                set_state(MISSION_DELIVER, DEL_INSERT, now_ms);
                return;
            }
            /* 用 K230 实时把车头压进 |y|<25mm、对准子区中心 */
            float omega = clampf(bearing * 2.6f, 1.8f);
            float v = 0.0f;
            if (fabsf(bearing) < 0.25f && zn.x_mm > 340.0f) {
                v = clampf((zn.x_mm - 320.0f) * 1.0f, 180.0f);
                if (v < 70.0f) v = 70.0f;
            }
            MotionCtrl_Vel(v, omega, 0U, now_ms);
            m.last_seen_ms = now_ms;
        } else if ((uint32_t)(now_ms - m.last_seen_ms) > RETURN_LOST_MS) {
            MotionCtrl_Stop(now_ms);
            set_state(MISSION_RETURN, RET_TURN_MEMORY, now_ms);
        }
        break;
    }

    case DEL_INSERT:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(m.deliver_push_mm, DELIVER_INSERT_SPEED_MM_S, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_DELIVER, DEL_OPEN_CLAW, now_ms);
        }
        break;

    case DEL_OPEN_CLAW:
        if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) {
                m.claw_cmd_sent = 1U;
            }
        } else if (res == MCTRL_DONE) {
            if (m.cargo_has_green) {
                m.unlocked = 1U;
                g_mission_status.normal_delivered++;
            }
            g_mission_status.deliver_count++;
            m.holding_cargo = 0U;
            m.cargo_mode = CARGO_NONE;
            m.cargo_has_green = 0U;
            m.target_type = 0xFFU;
            set_state(MISSION_DELIVER, DEL_REVERSE, now_ms);
        }
        break;

    case DEL_REVERSE:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-DELIVER_REVERSE_MM, DELIVER_REVERSE_SPEED_MM_S, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_DELIVER, DEL_TURN_OUT, now_ms);
        }
        break;

    case DEL_TURN_OUT:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn(LOCAL_ODOM_PI, 2.0f, 2.5f, 0U, now_ms);
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        }
        break;
    }
}

static void step_unstick(uint32_t now_ms, MotionCtrlResult res)
{
    switch ((UnstickSub)m.sub) {
    case UNS_OPEN_IF_EMPTY:
        if (MotionCtrl_ClawIsOpen()) {
            set_state(MISSION_UNSTICK, UNS_BACK, now_ms);
        } else if (!m.claw_cmd_sent) {
            if (MotionCtrl_Claw(CLAW_OPEN, now_ms)) m.claw_cmd_sent = 1U;
        } else if (res == MCTRL_DONE) {
            set_state(MISSION_UNSTICK, UNS_BACK, now_ms);
        }
        break;

    case UNS_BACK:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Distance(-UNSTICK_BACK_MM, 220.0f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            set_state(MISSION_UNSTICK, UNS_TURN, now_ms);
        }
        break;

    case UNS_TURN:
        if (m.entered) {
            m.entered = 0U;
            MotionCtrl_Turn((float)m.unstick_dir * UNSTICK_TURN_RAD,
                            2.0f, 2.5f, 1U, now_ms);
        } else if (res == MCTRL_DONE || res == MCTRL_STALLED) {
            if (m.holding_cargo) {
                set_state(MISSION_RETURN, RET_TURN_MEMORY, now_ms);
            } else {
                set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
            }
        }
        break;
    }
}

void Mission_Step(uint32_t now_ms)
{
    const CommVisionFrame *frame = VisionView_FreshFrame(now_ms);
    if (frame) {
        VisionView_UpdateHomeMemory(frame, now_ms);
    }

    MotionCtrlResult res = MotionCtrl_GetResult();

    switch (m.state) {
    case MISSION_BOOT_OPEN:
        step_boot_open(now_ms, res);
        break;
    case MISSION_SEARCH:
        step_search(now_ms, frame, res);
        break;
    case MISSION_APPROACH:
        step_approach(now_ms, frame, res);
        break;
    case MISSION_RETURN:
        step_return(now_ms, frame, res);
        break;
    case MISSION_DELIVER:
        step_deliver(now_ms, frame, res);
        break;
    case MISSION_UNSTICK:
        step_unstick(now_ms, res);
        break;
    default:
        set_state(MISSION_SEARCH, SEARCH_ENSURE_OPEN, now_ms);
        break;
    }

    sync_status(now_ms);
}
