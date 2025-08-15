## CRSF to DSHOT 转换器

STM32G030F6P6

PB3: CRSF_TX

PB7: CRSF_RX

PB0: DSHOT

![](pin.png)

电机启动需要首先解锁。设置解锁通道和解锁阈值：

```c
// 用于电机解锁的通道索引
#define ARM_CHANNEL_INDEX 4
#define ARM_CHANNEL_THRESHOLD 1500 // 解锁阈值
// 电机是否解锁
bool is_armed(void)
{
    return (crsf_get_channel(ARM_CHANNEL_INDEX) > ARM_CHANNEL_THRESHOLD);
}
```

电机更新核心逻辑：

```c
if(is_armed()){
    float throttle = crsf_get_channel_norm(2, 988, 2011);
    dshot_update_channel_norm(2, throttle, false);
}else{
    dshot_disarm(2);
}
```

​	crsf_get_channel_norm( )将index(从0开始)为2的通道(油门通道)的数值根据最小值988和最大值2011归一化为0~1之间的油门数值，随后更新到DSHOT输出。

​	若电机未解锁，则dshot_disarm( )令DSHOT输出数值0，表示锁定电机。