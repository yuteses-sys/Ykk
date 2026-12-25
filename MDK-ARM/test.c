#include <stdint.h>
#include <stdio.h>

#define LED_TICK_PERIOD_MS  10U  // 定时器扫描周期：10ms

/* 硬件控制回调函数指针类型：on = 1 表示点亮/鸣响，on = 0 表示熄灭/静音 */
typedef void (*LedHwWrite_fn)(uint8_t on);

/* 驱动对象句柄结构体（每个外设实例独占一份） */
typedef struct {
    LedHwWrite_fn hw_write;  // 绑定的底层硬件输出函数
    uint16_t on_ticks;       // 亮持续的节拍数 (on_ms / 10)
    uint16_t off_ticks;      // 灭持续的节拍数 (off_ms / 10)
    uint16_t timer_ticks;    // 当前阶段已计时的节拍数
    uint8_t  repeat_cnt;     // 剩余闪烁次数
    uint8_t  is_infinite;    // 1 = 无限循环，0 = 有限次数
    uint8_t  is_on;          // 当前输出状态：1 = 亮，0 = 灭
    uint8_t  is_running;     // 1 = 正在运行模式，0 = 已停止
} LedDev_t;

/**
 * @brief  1. 初始化驱动对象，绑定底层硬件函数
 */
void Led_Init(LedDev_t *dev, LedHwWrite_fn hw_write)
{
    /* TODO 1:
     * 1) 防御检查：如果 dev == NULL，直接 return
     * 2) 绑定 dev->hw_write，并将结构体里的其他运行状态清零
     * 3) 如果 dev->hw_write != NULL，调用一次 dev->hw_write(0) 确保初始熄灭
     */
    if(*dev == NULL||dev->hw_write == NULL)return;
    dev->hw_write = hw_write;
    dev->is_infinite = 0;
    dev->is_on = 0;
    dev->is_running = 0;
    dev->timer_ticks = 0;
    dev->repeat_cnt = 0;
    dev->on_ticks = 0;
    dev->is_infinite = 0;
}

/**
 * @brief  2. 启动指定的闪烁模式
 * @param  on_ms      单次亮的时间 (ms)，0 表示直接关闭
 * @param  off_ms     单次灭的时间 (ms)
 * @param  repeat_cnt 重复次数，0 表示无限循环
 */
void Led_StartPattern(LedDev_t *dev, uint16_t on_ms, uint16_t off_ms, uint8_t repeat_cnt)
{
    /* TODO 2:
     * 1) 防御检查：如果 dev == NULL || dev->hw_write == NULL，直接 return
     * 2) 计算 dev->on_ticks 和 dev->off_ticks（除以 LED_TICK_PERIOD_MS）
     * 3) 如果 on_ticks == 0：停止运行 (is_running = 0)，is_on = 0，调用 hw_write(0) 后 return
     * 4) 配置参数：
     *    - repeat_cnt == 0 时，is_infinite 置 1；否则置 0 并保存 repeat_cnt
     *    - 立刻进入亮灯状态：is_running = 1, is_on = 1, timer_ticks = 0, 调用 hw_write(1)
     */
    if(dev == NULL||dev->hw_write == NULL)return;
    dev->on_ticks = on_ms / LED_TICK_PERIOD_MS;
    dev->off_ticks = off_ms / LED_TICK_PERIOD_MS;
    if(dev->on_ticks == 0)
    {
        dev->is_running = 0;
        dev->is_on = 0;
        dev->hw_write(0);
        return ;
    }else
    {
        dev->is_running = 1;
        dev->is_on = 1;
        dev->hw_write(1);
        dev->timer_ticks++;
    }
    if(dev->repeat_cnt == 0)
    {
        dev->is_infinite = 1;
    }else
    {
        dev->is_infinite = 0;
        dev->repeat_cnt = repeat_cnt;
    }     

}

/**
 * @brief  3. 驱动心跳函数（每 10ms 在定时任务中调用一次）
 */
void Led_Tick_10ms(LedDev_t *dev)
{
    /* TODO 3:
     * 1) 如果 dev == NULL 或 !dev->is_running，直接 return
     * 2) dev->timer_ticks++
     * 3) 如果当前是亮状态 (dev->is_on == 1)：
     *    - 当 timer_ticks >= on_ticks 且 off_ticks > 0 时：
     *      切换为灭状态 (is_on = 0)，timer_ticks 清零，调用 dev->hw_write(0)
     * 4) 否则（当前是灭状态）：
     *    - 当 timer_ticks >= off_ticks 时（说明刚完整走完 1 个“亮+灭”周期）：
     *      a) 如果不是无限循环 (!dev->is_infinite)：
     *         repeat_cnt 减 1；若减到 0，则 is_running = 0 并直接 return
     *      b) 否则开启下一轮亮灯：is_on = 1，timer_ticks 清零，调用 dev->hw_write(1)
     */

}

/* ================== 以下是模拟板级硬件层 (BSP) 与应用层 ================== */
static int sim_time_ms = 0;

static void BSP_FaultLed_Write(uint8_t on) {
    printf("[%3dms] Fault_LED -> %s\n", sim_time_ms, on ? "ON" : "OFF");
}

static void BSP_RunLed_Write(uint8_t on) {
    printf("[%3dms] Run_LED   -> %s\n", sim_time_ms, on ? "ON" : "OFF");
}

int main(void)
{
    LedDev_t fault_led;
    LedDev_t run_led;

    // 绑定不同硬件引脚，共用同一份驱动代码
    Led_Init(&fault_led, BSP_FaultLed_Write);
    Led_Init(&run_led,   BSP_RunLed_Write);

    // 故障灯：亮 20ms，灭 30ms，闪 2 次后自动停止
    Led_StartPattern(&fault_led, 20, 30, 2);
    // 运行灯：亮 50ms，灭 50ms，无限循环
    Led_StartPattern(&run_led, 50, 50, 0);

    // 模拟系统运行 150ms（15 个 10ms 节拍）
    for (int i = 1; i <= 15; i++) {
        sim_time_ms = i * LED_TICK_PERIOD_MS;
        Led_Tick_10ms(&fault_led);
        Led_Tick_10ms(&run_led);
    }

    return 0;
}