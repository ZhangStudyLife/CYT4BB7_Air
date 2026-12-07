/*
 * 本文件属于第21届全国大学生智能汽车竞赛飞跃赛区全国冠军团队的开源代码。
 *
 * 代码总仓库：
 * https://github.com/ZhangStudyLife/HDUASC-SmartCar-21st-FlyOverMinefield
 *
 * 作者/维护者：杭电张跃哲
 * 作者主页：https://github.com/ZhangStudyLife/
 *
 * 本项目代码遵循 GNU GPL v3.0 或更高版本。
 * 转载、修改或再发布时，请保留本声明、作者署名和仓库链接，
 * 并按照许可证要求标明修改内容。
 *
 * 本文件中的第三方代码，其版权和许可证以原始声明及对应目录的 LICENSE 为准。
 */
#include "VL53L1X.h"
#include "zf_device_config.h"
#include <string.h>

#define VL53L1X_IIC_ADDR                 (0x52 >> 1) /* VL53L1X 的 7 位 IIC 地址 */
#define VL53L1X_IIC_DELAY                (100U)      /* 软 IIC 延时参数 */
#define VL53L1X_BUS_RECOVERY_PULSE       (9U)        /* 总线恢复脉冲数 */
#define VL53L1X_PROBE_RETRY              (3U)        /* 地址探测重试次数 */
#define VL53L1X_FW_RETRY                 (5U)        /* 固件状态读取重试次数 */
#define VL53L1X_BUS_RETRY                (5U)        /* 总线恢复重试次数 */
#define VL53L1X_READY_TIMEOUT            (1000U)     /* 初始化时等待 ready 超时计数 */

#define VL53L1X_REG_DEVICE_ADDRESS       (0x0001U)   /* 设备地址寄存器 */
#define VL53L1X_REG_GPIO_MUX_CTRL        (0x0030U)   /* GPIO 中断极性控制寄存器 */
#define VL53L1X_REG_GPIO_STATUS          (0x0031U)   /* 数据 ready 状态寄存器 */
#define VL53L1X_REG_INTERRUPT_CLEAR      (0x0086U)   /* 中断清除寄存器 */
#define VL53L1X_REG_RANGE_STATUS         (0x0089U)   /* 测距状态寄存器 */
#define VL53L1X_REG_DISTANCE_MM          (0x0096U)   /* 距离结果寄存器 */
#define VL53L1X_REG_FW_STATUS            (0x00E5U)   /* 固件状态寄存器 */
#define VL53L1X_GPIO_READY_MASK          (0x01U)     /* GPIO 状态寄存器的数据 ready 位 */
#define VL53L1X_GPIO_ACTIVE_LOW_MASK     (0x10U)     /* GPIO 极性控制寄存器的低有效位 */

typedef enum
{
    VL53L1X_STATE_IDLE = 0U,
    VL53L1X_STATE_READ_READY,
    VL53L1X_STATE_READ_STATUS,
    VL53L1X_STATE_READ_DISTANCE,
    VL53L1X_STATE_CLEAR_PUBLISH
} VL53L1X_state_enum;

/* 四路 TOF 的软 IIC 句柄 */
static soft_iic_info_struct s_vl53l1x_iic[VL53L1X_SENSOR_COUNT];
/* 已初始化成功并允许同步访问的 TOF 通道掩码 */
static uint8 s_vl53l1x_init_mask = 0U;
/* 四路 TOF 的数据 ready 有效电平 */
static uint8 s_vl53l1x_ready_level[VL53L1X_SENSOR_COUNT] = {0U, 0U, 0U, 0U};
/* 当前 TOF 分步更新状态 */
static VL53L1X_state_enum s_vl53l1x_state = VL53L1X_STATE_IDLE;
/* 当前更新周期检测到的数据 ready 通道掩码 */
static uint8 s_vl53l1x_pending_ready_mask = 0U;
/* 当前更新周期的状态寄存器 ACK 掩码 */
static uint8 s_vl53l1x_ack_status = 0U;
/* 当前更新周期的距离寄存器 ACK 掩码 */
static uint8 s_vl53l1x_ack_distance = 0U;
/* 当前更新周期的四路状态寄存器缓存 */
static volatile uint8 s_vl53l1x_status_buf[VL53L1X_SENSOR_COUNT][2];
/* 当前更新周期的四路距离寄存器缓存 */
static volatile uint8 s_vl53l1x_distance_buf[VL53L1X_SENSOR_COUNT][2];
/* 四路 TOF 的最新缓存数据 */
static VL53L1X_data_struct s_vl53l1x_data =
{
    {
        VL53L1X_INVALID_DISTANCE_MM,
        VL53L1X_INVALID_DISTANCE_MM,
        VL53L1X_INVALID_DISTANCE_MM,
        VL53L1X_INVALID_DISTANCE_MM
    },
    {0U, 0U, 0U, 0U},
    0U,
    0U
};

/* 四路 TOF 的 SCL 引脚表，顺序为 TOF1、TOF2、TOF3、TOF4 */
static const gpio_pin_enum s_vl53l1x_scl_pins[VL53L1X_SENSOR_COUNT] =
{
    VL53L1X_TOF1_SCL_PIN,
    VL53L1X_TOF2_SCL_PIN,
    VL53L1X_TOF3_SCL_PIN,
    VL53L1X_TOF4_SCL_PIN
};

/* 四路 TOF 的 SDA 引脚表，顺序为 TOF1、TOF2、TOF3、TOF4 */
static const gpio_pin_enum s_vl53l1x_sda_pins[VL53L1X_SENSOR_COUNT] =
{
    VL53L1X_TOF1_SDA_PIN,
    VL53L1X_TOF2_SDA_PIN,
    VL53L1X_TOF3_SDA_PIN,
    VL53L1X_TOF4_SDA_PIN
};

/*
 * 函数功能：将软 IIC 引脚配置为开漏输出并拉高空闲。
 * 输入参数：
 *   scl_pin：SCL 引脚
 *   sda_pin：SDA 引脚
 * 返回值：
 *   无
 */
static void VL53L1X_PinConfig(gpio_pin_enum scl_pin, gpio_pin_enum sda_pin)
{
    gpio_set_dir(scl_pin, GPO, GPO_OPEN_DTAIN);
    gpio_set_dir(sda_pin, GPO, GPO_OPEN_DTAIN);
    gpio_high(scl_pin);
    gpio_high(sda_pin);
}

/*
 * 函数功能：准备总线为上拉输入状态。
 * 输入参数：
 *   scl_pin：SCL 引脚
 *   sda_pin：SDA 引脚
 * 返回值：
 *   无
 */
static void VL53L1X_PrepareBus(gpio_pin_enum scl_pin, gpio_pin_enum sda_pin)
{
    gpio_init(scl_pin, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    gpio_init(sda_pin, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    gpio_set_dir(scl_pin, GPI, GPI_PULL_UP);
    gpio_set_dir(sda_pin, GPI, GPI_PULL_UP);
    system_delay_ms(1);
}

/*
 * 函数功能：在指定总线上执行恢复脉冲。
 * 输入参数：
 *   scl_pin：SCL 引脚
 *   sda_pin：SDA 引脚
 * 返回值：
 *   无
 */
static void VL53L1X_BusRecovery(gpio_pin_enum scl_pin, gpio_pin_enum sda_pin)
{
    uint8 index = 0U;

    gpio_init(scl_pin, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    gpio_init(sda_pin, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    system_delay_ms(1);

    for (index = 0U; index < VL53L1X_BUS_RECOVERY_PULSE; index++)
    {
        gpio_low(scl_pin);
        system_delay_ms(1);
        gpio_high(scl_pin);
        system_delay_ms(1);
    }

    gpio_low(sda_pin);
    system_delay_ms(1);
    gpio_high(scl_pin);
    system_delay_ms(1);
    gpio_high(sda_pin);
    system_delay_ms(1);
}

/*
 * 函数功能：扫描当前总线第一个有 ACK 的地址。
 * 输入参数：
 *   iic_obj：软 IIC 句柄
 * 返回值：
 *   扫描到的地址，失败返回 0xFF
 */
static uint8 VL53L1X_ScanFirstAckAddr(soft_iic_info_struct *iic_obj)
{
    uint8 addr = 0U;

    for (addr = 0x08U; addr <= 0x77U; addr++)
    {
        if (0U != soft_iic_probe_ack(iic_obj, addr))
        {
            return addr;
        }
    }

    return 0xFFU;
}

/*
 * 函数功能：读取 8 位寄存器。
 * 输入参数：
 *   iic_obj：软 IIC 句柄
 *   reg_addr：16 位寄存器地址
 *   reg_data：输出寄存器值指针
 * 返回值：
 *   无
 */
static void VL53L1X_ReadReg8(soft_iic_info_struct *iic_obj, uint16 reg_addr, uint8 *reg_data)
{
    soft_iic_write_16bit(iic_obj, reg_addr);
    *reg_data = soft_iic_read_8bit(iic_obj);
}

/*
 * 函数功能：重试读取固件状态寄存器。
 * 输入参数：
 *   iic_obj：软 IIC 句柄
 * 返回值：
 *   固件状态值，失败返回 0xFF
 */
static uint8 VL53L1X_ReadFwStatus(soft_iic_info_struct *iic_obj)
{
    uint8 fw_status = 0xFFU;
    uint8 retry = 0U;

    for (retry = 0U; retry < VL53L1X_FW_RETRY; retry++)
    {
        VL53L1X_ReadReg8(iic_obj, VL53L1X_REG_FW_STATUS, &fw_status);
        if (0xFFU != fw_status)
        {
            break;
        }
        system_delay_ms(1);
    }

    return fw_status;
}

/*
 * 函数功能：同步设置指定 TOF 总线的 SCL 电平。
 * 输入参数：
 *   bus_mask：参与操作的 TOF 通道掩码
 *   level：目标电平，0=低电平，非 0=高电平
 * 返回值：
 *   无
 */
static void VL53L1X_SetAllScl(uint8 bus_mask, uint8 level)
{
    uint8 index = 0U;

    for (index = 0U; index < VL53L1X_SENSOR_COUNT; index++)
    {
        if (0U == (bus_mask & (uint8)(1U << index)))
        {
            continue;
        }

        if (0U != level)
        {
            gpio_high((gpio_pin_enum)s_vl53l1x_iic[index].scl_pin);
        }
        else
        {
            gpio_low((gpio_pin_enum)s_vl53l1x_iic[index].scl_pin);
        }
    }
}

/*
 * 函数功能：同步设置指定 TOF 总线的 SDA 电平。
 * 输入参数：
 *   bus_mask：参与操作的 TOF 通道掩码
 *   level：目标电平，0=低电平，非 0=高电平
 * 返回值：
 *   无
 */
static void VL53L1X_SetAllSda(uint8 bus_mask, uint8 level)
{
    uint8 index = 0U;

    for (index = 0U; index < VL53L1X_SENSOR_COUNT; index++)
    {
        if (0U == (bus_mask & (uint8)(1U << index)))
        {
            continue;
        }

        if (0U != level)
        {
            gpio_high((gpio_pin_enum)s_vl53l1x_iic[index].sda_pin);
        }
        else
        {
            gpio_low((gpio_pin_enum)s_vl53l1x_iic[index].sda_pin);
        }
    }
}

/* 定时器每 10 us 推进一个总线阶段，空闲时停止计数。 */
#define VL53L1X_IIC_TICK_US  (10U)

typedef enum
{
    IIC_IDLE, IIC_START, IIC_START_LOW, IIC_SETUP, IIC_RISE, IIC_FALL,
    IIC_RESTART_RELEASE, IIC_RESTART_HIGH, IIC_STOP_LOW, IIC_STOP_HIGH, IIC_STOP
} VL53L1X_iic_phase;

/* 主循环在定时器停止时提交事务，ISR 在 STOP 后归还结果。 */
static volatile struct
{
    VL53L1X_iic_phase phase;
    uint8 buses;
    uint8 ack;
    uint8 tx[4];             /* 写地址、寄存器高低字节、读地址或待写数据 */
    uint8 rx_len;
    uint8 byte_index;
    uint8 bit_index;         /* 0..7 为数据位，8 为应答位 */
    volatile uint8 (*rx)[2];          /* 指向本次读取使用的静态四路缓存 */
} s_iic;

/* ready 寄存器在两次主循环调用之间由定时器填充。 */
static volatile uint8 s_ready_buf[VL53L1X_SENSOR_COUNT][2];

/* 启动一次寄存器访问。buses 为通道掩码，reg 为寄存器地址，
 * rx、len 指定读缓存和长度；len 为零时写入 value。无返回值。 */
static void VL53L1X_StartTransfer(uint8 buses, uint16 reg, volatile uint8 (*rx)[2], uint8 len, uint8 value)
{
    s_iic.buses = buses;
    s_iic.ack = buses;
    s_iic.tx[0] = VL53L1X_IIC_ADDR << 1U;
    s_iic.tx[1] = (uint8)(reg >> 8U);
    s_iic.tx[2] = (uint8)reg;
    s_iic.tx[3] = len ? (uint8)(s_iic.tx[0] | 1U) : value;
    s_iic.rx = rx;
    s_iic.rx_len = len;
    s_iic.byte_index = 0U;
    s_iic.bit_index = 0U;
    s_iic.phase = IIC_START;
    pit_enable(PIT_CH1);
}

/* PIT_CH1 中断推进一次 IIC 时序。无参数，无返回值。 */
void VL53L1X_IicTick(void)
{
    uint8 buses = s_iic.buses;
    uint8 byte = s_iic.byte_index;
    uint8 bit = s_iic.bit_index;
    uint8 level = 1U;
    uint8 i;

    switch (s_iic.phase)
    {
        case IIC_START:
            VL53L1X_SetAllSda(buses, 0U);
            s_iic.phase = IIC_START_LOW;
            break;
        case IIC_START_LOW:
            VL53L1X_SetAllScl(buses, 0U);
            s_iic.phase = IIC_SETUP;
            break;
        case IIC_SETUP:
            /* 开漏输出写 1 即释放 SDA，允许从机发送数据或 ACK。 */
            if (byte < 4U && bit < 8U)
                level = s_iic.tx[byte] & (0x80U >> bit);
            else if (byte >= 4U && bit == 8U)
                level = (byte + 1U == 4U + s_iic.rx_len);
            VL53L1X_SetAllSda(buses, level);
            s_iic.phase = IIC_RISE;
            break;
        case IIC_RISE:
            VL53L1X_SetAllScl(buses, 1U);
            s_iic.phase = IIC_FALL;
            break;
        case IIC_FALL:
            /* 在下降沿之前采样，各路独立累计 ACK 或拼接数据位。 */
            if ((byte < 4U && bit == 8U) || (byte >= 4U && bit < 8U))
            {
                for (i = 0U; i < VL53L1X_SENSOR_COUNT; i++)
                {
                    uint8 channel = (uint8)(1U << i);
                    if ((buses & channel) == 0U) continue;
                    level = gpio_get_level(s_vl53l1x_sda_pins[i]);
                    if (byte >= 4U)
                    {
                        volatile uint8 *data = &s_iic.rx[i][byte - 4U];
                        *data = (uint8)((*data << 1U) | level);
                    }
                    else if (level)
                        s_iic.ack &= (uint8)~channel;
                }
            }
            VL53L1X_SetAllScl(buses, 0U);
            s_iic.phase = IIC_SETUP;
            if (++s_iic.bit_index == 9U)
            {
                s_iic.bit_index = 0U;
                ++s_iic.byte_index;
                if (s_iic.byte_index == 4U + s_iic.rx_len)
                    s_iic.phase = IIC_STOP_LOW;
                else if (s_iic.byte_index == 3U && s_iic.rx_len)
                    s_iic.phase = IIC_RESTART_RELEASE;
            }
            break;
        case IIC_RESTART_RELEASE:
            VL53L1X_SetAllSda(buses, 1U);
            s_iic.phase = IIC_RESTART_HIGH;
            break;
        case IIC_RESTART_HIGH:
            VL53L1X_SetAllScl(buses, 1U);
            s_iic.phase = IIC_START;
            break;
        case IIC_STOP_LOW:
            VL53L1X_SetAllSda(buses, 0U);
            s_iic.phase = IIC_STOP_HIGH;
            break;
        case IIC_STOP_HIGH:
            VL53L1X_SetAllScl(buses, 1U);
            s_iic.phase = IIC_STOP;
            break;
        case IIC_STOP:
            VL53L1X_SetAllSda(buses, 1U);
            pit_disable(PIT_CH1);
            s_iic.phase = IIC_IDLE;
            break;
        case IIC_IDLE:
            break;
    }
}

/*
 * 函数功能：初始化指定一路 TOF。
 * 输入参数：
 *   index：通道索引，0=TOF1，1=TOF2，2=TOF3，3=TOF4
 * 返回值：
 *   1：初始化成功
 *   0：初始化失败
 */
static uint8 VL53L1X_InitSingle(uint8 index)
{
    uint8 retry = 0U;
    uint8 addr_retry = 0U;
    uint8 addr_ok = 0U;
    uint8 fw_status = 0xFFU;
    uint8 scan_addr = 0xFFU;
    uint8 gpio_mux_ctrl = VL53L1X_GPIO_ACTIVE_LOW_MASK;
    uint8 gpio_status = 0xFFU;
    uint8 channel_mask = (uint8)(1U << index);
    uint8 data_buffer[2 + sizeof(dl1b_config_file)];
    uint16 timeout_count = 0U;
    gpio_pin_enum scl_pin = s_vl53l1x_scl_pins[index];
    gpio_pin_enum sda_pin = s_vl53l1x_sda_pins[index];

    s_vl53l1x_init_mask &= (uint8)(~channel_mask);

    for (retry = 0U; retry <= VL53L1X_BUS_RETRY; retry++)
    {
        VL53L1X_PrepareBus(scl_pin, sda_pin);
        soft_iic_init(&s_vl53l1x_iic[index], VL53L1X_IIC_ADDR, VL53L1X_IIC_DELAY, scl_pin, sda_pin);
        VL53L1X_PinConfig(scl_pin, sda_pin);

        addr_ok = 0U;
        for (addr_retry = 0U; addr_retry < VL53L1X_PROBE_RETRY; addr_retry++)
        {
            if (0U != soft_iic_probe_ack(&s_vl53l1x_iic[index], VL53L1X_IIC_ADDR))
            {
                addr_ok = 1U;
                break;
            }
            system_delay_ms(1);
        }

        if (0U == addr_ok)
        {
            scan_addr = VL53L1X_ScanFirstAckAddr(&s_vl53l1x_iic[index]);
            if (VL53L1X_IIC_ADDR == scan_addr)
            {
                addr_ok = 1U;
                system_delay_ms(10);
            }
            else
            {
                VL53L1X_BusRecovery(scl_pin, sda_pin);
                system_delay_ms(10);
                continue;
            }
        }

        fw_status = VL53L1X_ReadFwStatus(&s_vl53l1x_iic[index]);
        if (0xFFU != fw_status)
        {
            break;
        }

        VL53L1X_BusRecovery(scl_pin, sda_pin);
        system_delay_ms(10);
    }

    if ((0xFFU == fw_status) || (0U == (fw_status & 0x01U)))
    {
        return 0U;
    }

    data_buffer[0] = (uint8)(VL53L1X_REG_DEVICE_ADDRESS >> 8U);
    data_buffer[1] = (uint8)(VL53L1X_REG_DEVICE_ADDRESS & 0xFFU);
    memcpy(&data_buffer[2], (const uint8 *)dl1b_config_file, sizeof(dl1b_config_file));
    soft_iic_transfer_8bit_array(&s_vl53l1x_iic[index],
                                 data_buffer,
                                 2U + sizeof(dl1b_config_file),
                                 data_buffer,
                                 0U);

    /* 根据 GPIO 极性配置保存该路传感器的数据 ready 有效电平。 */
    VL53L1X_ReadReg8(&s_vl53l1x_iic[index], VL53L1X_REG_GPIO_MUX_CTRL, &gpio_mux_ctrl);
    s_vl53l1x_ready_level[index] =
        (0U != (gpio_mux_ctrl & VL53L1X_GPIO_ACTIVE_LOW_MASK)) ? 0U : 1U;

    while (1)
    {
        VL53L1X_ReadReg8(&s_vl53l1x_iic[index], VL53L1X_REG_GPIO_STATUS, &gpio_status);
        if ((gpio_status & VL53L1X_GPIO_READY_MASK) == s_vl53l1x_ready_level[index])
        {
            break;
        }

        timeout_count++;
        if (timeout_count > VL53L1X_READY_TIMEOUT)
        {
            return 0U;
        }
        system_delay_ms(1);
    }

    s_vl53l1x_init_mask |= channel_mask;
    return 1U;
}

/*
 * 函数功能：初始化四路 VL53L1X。
 * 输入参数：
 *   无
 * 返回值：
 *   无
 */
void VL53L1X_Init(void)
{
    uint8 index = 0U;

    if (s_iic.phase != IIC_IDLE)
    {
        pit_disable(PIT_CH1);
        s_iic.phase = IIC_IDLE;
    }
    s_vl53l1x_init_mask = 0U;
    s_vl53l1x_state = VL53L1X_STATE_IDLE;
    s_vl53l1x_pending_ready_mask = 0U;
    s_vl53l1x_ack_status = 0U;
    s_vl53l1x_ack_distance = 0U;
    s_vl53l1x_data.fresh_mask = 0U;
    s_vl53l1x_data.sample_seq = 0U;

    for (index = 0U; index < VL53L1X_SENSOR_COUNT; index++)
    {
        s_vl53l1x_data.distance_mm[index] = VL53L1X_INVALID_DISTANCE_MM;
        s_vl53l1x_data.valid[index] = 0U;
        s_vl53l1x_ready_level[index] = 0U;
        if (VL53L1X_InitSingle(index))
        {
            VL53L1X_PinConfig(s_vl53l1x_scl_pins[index], s_vl53l1x_sda_pins[index]);
        }
    }
    if (s_vl53l1x_init_mask)
    {
        pit_us_init(PIT_CH1, VL53L1X_IIC_TICK_US);
        pit_disable(PIT_CH1);
        pit_isr_flag_clear(PIT_CH1);
    }
}

/*
 * 函数功能：请求启动一次四路 VL53L1X 测距更新。
 * 输入参数：
 *   无
 * 返回值：
 *   无
 */
void VL53L1X_RequestUpdate(void)
{
    if ((VL53L1X_STATE_IDLE != s_vl53l1x_state) || (0U == s_vl53l1x_init_mask))
    {
        return;
    }

    s_vl53l1x_pending_ready_mask = 0U;
    s_vl53l1x_ack_status = 0U;
    s_vl53l1x_ack_distance = 0U;
    s_vl53l1x_state = VL53L1X_STATE_READ_READY;
    VL53L1X_StartTransfer(s_vl53l1x_init_mask, VL53L1X_REG_GPIO_STATUS, s_ready_buf, 1U, 0U);
}

/*
 * 函数功能：处理已完成的 IIC 事务并推进更新，传输中立即返回。
 * 输入参数：
 *   无
 * 返回值：
 *   无
 */
void VL53L1X_TaskStep(void)
{
    uint8 index = 0U;
    uint8 channel_mask = 0U;
    uint8 ack_ready = 0U;
    uint8 ack_clear = 0U;
    uint8 publish_mask = 0U;
    uint16 raw_distance_mm = 0U;
    uint16 clipped_distance_mm = 0U;

    if (s_iic.phase != IIC_IDLE) return;

    switch (s_vl53l1x_state)
    {
        case VL53L1X_STATE_READ_READY:
            ack_ready = s_iic.ack;

            for (index = 0U; index < VL53L1X_SENSOR_COUNT; index++)
            {
                channel_mask = (uint8)(1U << index);
                if ((0U != (ack_ready & channel_mask)) &&
                    ((s_ready_buf[index][0] & VL53L1X_GPIO_READY_MASK) ==
                     s_vl53l1x_ready_level[index]))
                {
                    s_vl53l1x_pending_ready_mask |= channel_mask;
                }
            }

            if (s_vl53l1x_pending_ready_mask == 0U)
            {
                s_vl53l1x_state = VL53L1X_STATE_IDLE;
                break;
            }
            s_vl53l1x_state = VL53L1X_STATE_READ_STATUS;
            VL53L1X_StartTransfer(s_vl53l1x_pending_ready_mask, VL53L1X_REG_RANGE_STATUS,
                                  s_vl53l1x_status_buf, 1U, 0U);
            break;

        case VL53L1X_STATE_READ_STATUS:
            s_vl53l1x_ack_status = s_iic.ack;
            s_vl53l1x_state = VL53L1X_STATE_READ_DISTANCE;
            VL53L1X_StartTransfer(s_vl53l1x_pending_ready_mask, VL53L1X_REG_DISTANCE_MM,
                                  s_vl53l1x_distance_buf, 2U, 0U);
            break;

        case VL53L1X_STATE_READ_DISTANCE:
            s_vl53l1x_ack_distance = s_iic.ack;
            s_vl53l1x_state = VL53L1X_STATE_CLEAR_PUBLISH;
            VL53L1X_StartTransfer(s_vl53l1x_pending_ready_mask, VL53L1X_REG_INTERRUPT_CLEAR,
                                  NULL, 0U, 1U);
            break;

        case VL53L1X_STATE_CLEAR_PUBLISH:
            ack_clear = s_iic.ack;
            publish_mask = (uint8)(s_vl53l1x_pending_ready_mask & ack_clear);

            if (0U != publish_mask)
            {
                s_vl53l1x_data.fresh_mask = publish_mask;

                for (index = 0U; index < VL53L1X_SENSOR_COUNT; index++)
                {
                    channel_mask = (uint8)(1U << index);
                    if (0U == (publish_mask & channel_mask))
                    {
                        continue;
                    }

                    if (((s_vl53l1x_ack_status & channel_mask) == 0U) ||
                        ((s_vl53l1x_ack_distance & channel_mask) == 0U) ||
                        (0x89U != s_vl53l1x_status_buf[index][0]))
                    {
                        s_vl53l1x_data.valid[index] = 0U;
                        s_vl53l1x_data.distance_mm[index] = VL53L1X_INVALID_DISTANCE_MM;
                        continue;
                    }

                    raw_distance_mm = (uint16)(((uint16)s_vl53l1x_distance_buf[index][0] << 8U) |
                        s_vl53l1x_distance_buf[index][1]);
                    clipped_distance_mm = raw_distance_mm;
                    if (clipped_distance_mm > (uint16)VL53L1X_VALID_RANGE_MAX)
                    {
                        clipped_distance_mm = (uint16)VL53L1X_VALID_RANGE_MAX;
                    }

                    s_vl53l1x_data.distance_mm[index] = clipped_distance_mm;
                    s_vl53l1x_data.valid[index] = 1U;
                }

                s_vl53l1x_data.sample_seq++;
            }

            s_vl53l1x_pending_ready_mask = 0U;
            s_vl53l1x_state = VL53L1X_STATE_IDLE;
            break;

        default:
            s_vl53l1x_state = VL53L1X_STATE_IDLE;
            break;
    }

}

/*
 * 函数功能：在允许 PIT 中断的前台同步完成一次四路 VL53L1X 更新。
 * 输入参数：
 *   无
 * 返回值：
 *   无
 */
void VL53L1X_Update(void)
{
    VL53L1X_RequestUpdate();
    while (VL53L1X_STATE_IDLE != s_vl53l1x_state)
    {
        VL53L1X_TaskStep();
    }
}

/*
 * 函数功能：获取四路 VL53L1X 最新缓存数据。
 * 输入参数：
 *   无
 * 返回值：
 *   指向内部缓存的只读指针
 */
const VL53L1X_data_struct *VL53L1X_GetData(void)
{
    return &s_vl53l1x_data;
}
