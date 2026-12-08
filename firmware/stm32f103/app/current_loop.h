/** 阅读定位：REF电流环桥接：REF模式由PendSV独占PI，ADC只交单槽包；共享邮箱/代次/提交用保存恢复PRIMASK的短临界区，数学运算不持锁。main只导出停机记录。历史normal/diag路径由编译宏隔离，不能把其启动benchmark说明套到默认REF。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** 1kHz电流环适配：默认REF由PendSV独占PI；历史模式main计算，ADC交包/UEV确认。 */
#ifndef APP_CURRENT_LOOP_H
#define APP_CURRENT_LOOP_H
#include "board_config.h"
#include "sample_frame.h"
#include "sensor_input.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void current_loop_init(void);
/** 首次DEVICE出口：调用者先撤MOE，临界区内只保存整数；Reset清，abort保留。
 * reason命名和detail单位见docs；seq/time未知时为0。 */
void current_loop_device_failure(unsigned reason,uint32_t sequence,uint32_t device_us,uint32_t detail);
/** 准备资格：默认REF仅检查模型核/候选配置，不执行合成计时；历史normal才检查32次benchmark。 */
bool current_loop_is_ready(void);
/** 只读历史准备benchmark失败标记；默认REF不运行该测试，不解除任何输出资格。 */
bool current_loop_timing_failed(void);
void current_loop_begin(uint32_t generation, sensor_offset_t offset);
void current_loop_abort(void);
/** 先禁止输出，再冻结本动作第一次实验保护证据；reason1U/2V/3W/4端点/5序号/6位移/7id/8iq/9跟踪/10预测不可行。 */
void current_loop_capture_trip(unsigned reason,const motor_sample_t *sample,int32_t detail);
/* ADC 配对的控制数据。速度差分未就绪时 speed_dt_us 为 0。 */
typedef struct {
    uint32_t started_us;
#if BOARD_SPEED_LOOP
    float speed_rad_s;
    uint32_t speed_midpoint_us, speed_dt_us;
#endif
#if BOARD_POSITION_LOOP || BOARD_JOINT_MODE
    int16_t position_count; /**< 与本次ADC同拍，已通过动作位移检查。 */
#endif
#if BOARD_DQ_VECTOR_DIAGNOSTIC
    uint16_t commanded_duty; /**< 当前按时间选中的点，实际生效值由板层另行确认。 */
#endif
} current_loop_context_t;
void current_loop_queue(const motor_sample_t *sample, const current_loop_context_t *context);
void current_loop_poll(void);
/** board自然UEV持锁确认后才能采纳临时PI；序号/代次不匹配拒绝。 */
bool current_loop_applied(uint32_t generation,uint32_t sequence,uint32_t event_us);
/** 停机后有限RAM块导出，不占输出IRQ或改变参考。 */
bool current_loop_report_poll(void);
#ifdef __cplusplus
}
#endif
#endif
