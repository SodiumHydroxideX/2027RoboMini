/*
 * CY-Z 模块使用说明
 *
 * 1. 串口配置
 *    模块连接 USART3(PB10/PB11), 波特率 115200, 8 位数据位, 无校验, 1 位停止位。
 *    当前串口句柄由 CYZ_MPU_MODULE_UART_HANDLE 指定为 huart3，可在CY-Z.h 中修改。
 *
 * 2. 初始化
 *    在 main.c 中执行完 MX_USART2_UART_Init() 后调用：
 *
 *        if (CYZ_Init(CYZ_INTERFACE_UART) != HAL_OK)
 *        {
 *            Error_Handler();
 *        }
 *
 * 3. 串口中断回调
 *    在 main.c 中加入以下回调。SDK 会接收并自动完成帧头、帧尾和 CRC 校验：
 *
 *        void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
 *        {
 *            CYZ_UART_RxCpltCallback(huart);
 *        }
 *
 *        void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
 *        {
 *            CYZ_UART_ErrorCallback(huart);
 *        }
 *
 * 4. 查看角度数据
 *    收到至少一帧有效遥测数据后, 可在主循环中读取：
 *
 *        float angle_deg;
 *        float gyro_dps;
 *
 *        if (CYZ_HasTelemetry())
 *        {
 *            angle_deg = CYZ_GetAngleDeg();
 *            gyro_dps  = CYZ_GetGyroDps();
 *        }
 *
 *    angle_deg 是积分角度, 单位为度。
 *    gyro_dps 是零速冻结后的角速度, 单位为度每秒。
 *
 * 5. 使用 Keil 调试器直接查看
 *    进入 Debug 模式, 打开 Watch 1, 添加下面三个表达式：
 *
 *        g_cyz.latest_telemetry.angle_deg
 *        g_cyz.latest_telemetry.gyro_filtered_dps
 *        g_cyz.telemetry_frame_count
 *
 *    telemetry_frame_count 持续增加表示串口接收和协议解析正常。
 *    如果计数一直为 0, 请检查模块供电、TX/RX 是否交叉连接、共地以及 115200 波特率。
 */

#include "CY-Z.h"

CYZ_Handle g_cyz;
CYZ_Interface g_cyz_interface = CYZ_INTERFACE_NONE;

/**
 * @brief 选择串口或 I2C，并初始化所选的 CY-Z 通信路径。
 * @param interface CYZ_INTERFACE_UART 或 CYZ_INTERFACE_I2C。
 * @note 串口模式会启动中断接收；I2C 模式使用 CubeMX 已初始化好的 I2C 外设。
 * @return HAL_OK 表示选择成功；非法接口或串口接收启动失败时返回错误。
 */
HAL_StatusTypeDef CYZ_Init(CYZ_Interface interface)
{
    HAL_StatusTypeDef status;

    if ((g_cyz_interface == CYZ_INTERFACE_UART) &&
        (interface != CYZ_INTERFACE_UART)) {
        (void)CYZ_Driver_StopReceiveDMA(&g_cyz);
    }

    g_cyz_interface = CYZ_INTERFACE_NONE;
    if (interface == CYZ_INTERFACE_I2C) {
        g_cyz_interface = CYZ_INTERFACE_I2C;
        return HAL_OK;
    }
    if (interface != CYZ_INTERFACE_UART) {
        return HAL_ERROR;
    }
    if (CYZ_Driver_Init(&g_cyz, CYZ_MPU_MODULE_UART_HANDLE) != CYZ_OK) {
        return HAL_ERROR;
    }
    g_cyz_interface = CYZ_INTERFACE_UART;
    status = CYZ_Driver_StartReceiveDMA(&g_cyz);
    if (status != HAL_OK) {
        g_cyz_interface = CYZ_INTERFACE_NONE;
    }
    return status;
}

/** @brief 解析模块串口循环 DMA 新收到的数据。 */
void CYZ_UART_DMA_Process(void)
{
    if (g_cyz_interface == CYZ_INTERFACE_UART) {
        (void)CYZ_Driver_ProcessDMA(&g_cyz);
    }
}

/**
 * @brief 处理 CY-Z 串口接收完成事件。
 * @param huart 发生接收完成事件的串口句柄。
 * @note 在 HAL_UART_RxCpltCallback() 中调用本函数；函数会解析当前字节并继续接收。
 */
void CYZ_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (g_cyz_interface == CYZ_INTERFACE_UART) {
        CYZ_Driver_UART_RxCpltCallback(&g_cyz, huart);
    }
}

/**
 * @brief 处理 CY-Z 串口错误并恢复接收。
 * @param huart 发生错误的串口句柄。
 * @note 在 HAL_UART_ErrorCallback() 中调用，用于清理半帧数据并重新启动接收。
 */
void CYZ_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (g_cyz_interface == CYZ_INTERFACE_UART) {
        CYZ_Driver_UART_ErrorCallback(&g_cyz, huart);
    }
}

/**
 * @brief 判断是否已经收到过有效遥测帧。
 * @return 非 0 表示角度数据可以读取；0 表示尚未收到有效遥测数据。
 */
uint8_t CYZ_HasTelemetry(void)
{
    return (uint8_t)((g_cyz_interface == CYZ_INTERFACE_UART) &&
                     (g_cyz.telemetry_frame_count != 0U));
}

/**
 * @brief 获取最近一帧遥测数据的序号。
 * @return 16 位帧序号；设备每发送一帧数据，序号自动增加。
 * @note 建议先调用 CYZ_HasTelemetry() 判断数据是否有效。
 */
uint16_t CYZ_GetSequence(void)
{
    return g_cyz.latest_telemetry.sequence;
}

/**
 * @brief 获取最近一帧的积分角度。
 * @return 当前积分角度，单位为度。
 * @note 建议先调用 CYZ_HasTelemetry()；也可在 Keil Watch 中查看 g_cyz.latest_telemetry.angle_deg。
 */
float CYZ_GetAngleDeg(void)
{
    return g_cyz.latest_telemetry.angle_deg;
}

/**
 * @brief 获取最近一帧的输出角速度。
 * @return 零速冻结后的角速度，单位为度每秒。
 * @note 建议先调用 CYZ_HasTelemetry()；也可查看 g_cyz.latest_telemetry.gyro_filtered_dps。
 */
float CYZ_GetGyroDps(void)
{
    return g_cyz.latest_telemetry.gyro_filtered_dps;
}

/** @brief 使用所选接口读取角度和角速度。 */
HAL_StatusTypeDef CYZ_ReadAngle(CYZ_Interface interface,
                                float *angle, float *gyro)
{
#if CYZ_USE_I2C
    CYZ_I2C_Data i2c_data;
#endif

    if ((angle == 0) || (gyro == 0)) {
        return HAL_ERROR;
    }
    if (interface != g_cyz_interface) {
        if (CYZ_Init(interface) != HAL_OK) {
            return HAL_ERROR;
        }
        if (interface == CYZ_INTERFACE_UART) {
            (void)CYZ_SetReportRate(CYZ_MPU_UART_REPORT_RATE);
        }
    }
    if (interface == CYZ_INTERFACE_UART) {
        CYZ_UART_DMA_Process();
        if (CYZ_HasTelemetry() == 0U) {
            return HAL_BUSY;
        }
        *angle = CYZ_GetAngleDeg();
        *gyro = CYZ_GetGyroDps();
        return HAL_OK;
    }
    if (interface == CYZ_INTERFACE_I2C) {
#if CYZ_USE_I2C
        if (CYZ_I2C_ReadData(&i2c_data) != CYZ_I2C_OK) {
            return HAL_BUSY;
        }
        *angle = i2c_data.angle_deg;
        *gyro = i2c_data.gyro_dps;
        return HAL_OK;
#else
        return HAL_ERROR;
#endif
    }
    return HAL_ERROR;
}

/**
 * @brief 发送角度归零命令。
 * @return HAL_OK 仅表示命令发送成功，设备执行结果需要查看返回的 ACK 帧。
 * @note 调用前必须保持模块静止；本命令只清除积分角度。
 */
HAL_StatusTypeDef CYZ_ZeroAngle(void)
{
    if (g_cyz_interface == CYZ_INTERFACE_I2C) {
#if CYZ_USE_I2C
        return (CYZ_I2C_ZeroAngle() == CYZ_I2C_OK) ? HAL_OK : HAL_ERROR;
#else
        return HAL_ERROR;
#endif
    }
    if (g_cyz_interface != CYZ_INTERFACE_UART) {
        return HAL_ERROR;
    }
    return CYZ_Driver_ZeroAngle(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 发送运行中零偏重新估计命令，并在成功后清除积分角度。
 * @return HAL_OK 仅表示命令发送成功，设备执行结果需要查看返回的 ACK 帧。
 * @note 调用前必须保持模块静止；估计过程约持续 2 秒，期间遥测可能暂停。
 */
HAL_StatusTypeDef CYZ_ReestimateBias(void)
{
    if (g_cyz_interface == CYZ_INTERFACE_I2C) {
#if CYZ_USE_I2C
        return (CYZ_I2C_ReestimateBias() == CYZ_I2C_OK) ? HAL_OK : HAL_ERROR;
#else
        return HAL_ERROR;
#endif
    }
    if (g_cyz_interface != CYZ_INTERFACE_UART) {
        return HAL_ERROR;
    }
    return CYZ_Driver_ReestimateBias(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 查询模块当前的遥测上报频率。
 * @return HAL_OK 表示命令发送成功。
 * @note 返回 ACK 的 result 字段为频率枚举值，而不是普通执行结果。
 */
HAL_StatusTypeDef CYZ_GetReportRate(void)
{
    return CYZ_Driver_GetReportRate(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 设置模块的遥测上报频率。
 * @param rate 上报频率，可选择 10Hz、20Hz、50Hz、100Hz、200Hz 或询问模式。
 * @return HAL_OK 表示命令发送成功；参数非法时返回 HAL_ERROR。
 */
HAL_StatusTypeDef CYZ_SetReportRate(CYZ_ReportRate rate)
{
    return CYZ_Driver_SetReportRate(&g_cyz, rate, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 在询问模式下请求模块回复一帧角度和角速度数据。
 * @return HAL_OK 表示询问命令发送成功。
 * @note 只有设置为询问模式时模块才回复；主动上报模式下不回复本命令。
 */
HAL_StatusTypeDef CYZ_QueryTelemetry(void)
{
    return CYZ_Driver_QueryTelemetry(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 开始角速度比例因子校准。
 * @param turns 校准旋转圈数，只允许使用 1、2、3 或 6。
 * @return HAL_OK 表示命令发送成功；圈数非法时返回 HAL_ERROR。
 * @note 开始校准前必须保持模块静止，收到成功 ACK 后再按同一方向转动。
 */
HAL_StatusTypeDef CYZ_StartScaleCalibration(uint8_t turns)
{
    return CYZ_Driver_StartScaleCalibration(&g_cyz, turns,
                                         CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 完成比例因子校准并请求模块保存结果。
 * @return HAL_OK 表示命令发送成功，最终是否保存成功由 ACK 结果决定。
 * @note 转完指定圈数后停止并保持静止，再调用本函数。
 */
HAL_StatusTypeDef CYZ_FinishScaleCalibration(void)
{
    return CYZ_Driver_FinishScaleCalibration(&g_cyz,
                                          CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 取消当前比例因子校准且不保存结果。
 * @return HAL_OK 表示取消命令发送成功。
 */
HAL_StatusTypeDef CYZ_CancelScaleCalibration(void)
{
    return CYZ_Driver_CancelScaleCalibration(&g_cyz,
                                          CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 查询模块当前保存的角速度比例因子。
 * @return HAL_OK 表示查询命令发送成功。
 * @note 模块返回比例因子响应帧，可从 g_cyz.latest_frame.data.scale 中读取。
 */
HAL_StatusTypeDef CYZ_GetScaleFactor(void)
{
    return CYZ_Driver_GetScaleFactor(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 请求模块进入 Bootloader 固件升级模式。
 * @return HAL_OK 表示进入升级模式命令发送成功。
 * @note 模块回复成功 ACK 后会复位，随后开始发送 Bootloader 心跳帧。
 */
HAL_StatusTypeDef CYZ_EnterBootloader(void)
{
    return CYZ_Driver_EnterBootloader(&g_cyz, CYZ_DEFAULT_TX_TIMEOUT_MS);
}

#if CYZ_USE_I2C

/* CY-Z I2C register map used by the STM32 master. */
#define CYZ_I2C_REG_DATA_START      0x00U
#define CYZ_I2C_REG_COMMAND         0x20U
#define CYZ_I2C_REG_COMMAND_STATUS  0x21U
#define CYZ_I2C_WHO_AM_I            0x71U
#define CYZ_I2C_PROTOCOL_VERSION    0x01U
#define CYZ_I2C_RECOVERY_INTERVAL   200U

static uint32_t cyz_i2c_last_recovery_tick;

/**
 * @brief I2C 拔插或中断传输后，发送 9 个时钟和 STOP 释放总线。
 */
static void cyz_i2c_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t now = HAL_GetTick();
    uint8_t i;

    if ((now - cyz_i2c_last_recovery_tick) <
        CYZ_I2C_RECOVERY_INTERVAL) {
        return;
    }
    cyz_i2c_last_recovery_tick = now;
    (void)HAL_I2C_DeInit(CYZ_MPU_I2C_HANDLE);

    HAL_GPIO_WritePin(CYZ_MPU_I2C_SCL_GPIO_Port,
                      CYZ_MPU_I2C_SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(CYZ_MPU_I2C_SDA_GPIO_Port,
                      CYZ_MPU_I2C_SDA_Pin, GPIO_PIN_SET);
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = CYZ_MPU_I2C_SCL_Pin;
    HAL_GPIO_Init(CYZ_MPU_I2C_SCL_GPIO_Port, &gpio);
    gpio.Pin = CYZ_MPU_I2C_SDA_Pin;
    HAL_GPIO_Init(CYZ_MPU_I2C_SDA_GPIO_Port, &gpio);

    for (i = 0U; i < 9U; ++i) {
        HAL_GPIO_WritePin(CYZ_MPU_I2C_SCL_GPIO_Port,
                          CYZ_MPU_I2C_SCL_Pin, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(CYZ_MPU_I2C_SCL_GPIO_Port,
                          CYZ_MPU_I2C_SCL_Pin, GPIO_PIN_SET);
        HAL_Delay(1U);
    }
    HAL_GPIO_WritePin(CYZ_MPU_I2C_SCL_GPIO_Port,
                      CYZ_MPU_I2C_SCL_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CYZ_MPU_I2C_SDA_GPIO_Port,
                      CYZ_MPU_I2C_SDA_Pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(CYZ_MPU_I2C_SCL_GPIO_Port,
                      CYZ_MPU_I2C_SCL_Pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(CYZ_MPU_I2C_SDA_GPIO_Port,
                      CYZ_MPU_I2C_SDA_Pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    (void)HAL_I2C_Init(CYZ_MPU_I2C_HANDLE);
}

static uint16_t cyz_i2c_read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] |
                      ((uint16_t)data[1] << 8U));
}

static uint32_t cyz_i2c_read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

/**
 * @brief 通过寄存器指针 + repeated-start 读取完整 I2C 数据块。
 * @param data 输出解析后的状态和物理量，不能为 NULL。
 * @return 详细的总线、身份、版本、CRC 或数据有效性检查结果。
 */
CYZ_I2C_Result CYZ_I2C_ReadData(CYZ_I2C_Data *data)
{
    uint8_t raw[CYZ_I2C_DATA_BLOCK_SIZE];
    uint16_t received_crc;
    uint16_t calculated_crc;
    HAL_StatusTypeDef hal_status;

    if (g_cyz_interface != CYZ_INTERFACE_I2C) {
        return CYZ_I2C_ERROR_INTERFACE;
    }
    if (data == 0) {
        return CYZ_I2C_ERROR_ARGUMENT;
    }

    hal_status = HAL_I2C_Mem_Read(CYZ_MPU_I2C_HANDLE,
                                  CYZ_I2C_DEVICE_ADDRESS,
                                  CYZ_I2C_REG_DATA_START,
                                  I2C_MEMADD_SIZE_8BIT,
                                  raw,
                                  CYZ_I2C_DATA_BLOCK_SIZE,
                                  CYZ_I2C_TIMEOUT_MS);
    if (hal_status != HAL_OK) {
        cyz_i2c_recover();
        return CYZ_I2C_ERROR_BUS;
    }
    if (raw[0] != CYZ_I2C_WHO_AM_I) {
        return CYZ_I2C_ERROR_IDENTITY;
    }
    if (raw[1] != CYZ_I2C_PROTOCOL_VERSION) {
        return CYZ_I2C_ERROR_VERSION;
    }

    received_crc = cyz_i2c_read_u16_le(&raw[18]);
    calculated_crc = CYZ_CRC16_Modbus(raw, 18U);
    if (received_crc != calculated_crc) {
        return CYZ_I2C_ERROR_CRC;
    }

    data->status = cyz_i2c_read_u16_le(&raw[2]);
    data->data_sequence = cyz_i2c_read_u16_le(&raw[4]);
    data->sample_hz = cyz_i2c_read_u16_le(&raw[6]);
    data->angle_cdeg = (int32_t)cyz_i2c_read_u32_le(&raw[8]);
    data->gyro_cdps = (int32_t)cyz_i2c_read_u32_le(&raw[12]);
    data->temp_centi_c = (int16_t)cyz_i2c_read_u16_le(&raw[16]);
    data->angle_deg = (float)data->angle_cdeg / 100.0f;
    data->gyro_dps = (float)data->gyro_cdps / 100.0f;
    data->temp_c = (float)data->temp_centi_c / 100.0f;

    if ((data->status & CYZ_I2C_STATUS_DATA_VALID) == 0U) {
        return CYZ_I2C_ERROR_DATA_INVALID;
    }
    return CYZ_I2C_OK;
}

/**
 * @brief 向 CY-Z 的 I2C COMMAND 寄存器写入命令。
 * @note HAL 使用左移后的设备地址；不要把 0x42 直接传给 HAL。
 */
CYZ_I2C_Result CYZ_I2C_WriteCommand(uint8_t command)
{
    HAL_StatusTypeDef hal_status;

    if (g_cyz_interface != CYZ_INTERFACE_I2C) {
        return CYZ_I2C_ERROR_INTERFACE;
    }
    if ((command != CYZ_I2C_COMMAND_ZERO_ANGLE) &&
        (command != CYZ_I2C_COMMAND_REBIAS)) {
        return CYZ_I2C_ERROR_ARGUMENT;
    }

    hal_status = HAL_I2C_Mem_Write(CYZ_MPU_I2C_HANDLE,
                                   CYZ_I2C_DEVICE_ADDRESS,
                                   CYZ_I2C_REG_COMMAND,
                                   I2C_MEMADD_SIZE_8BIT,
                                   &command,
                                   1U,
                                   CYZ_I2C_TIMEOUT_MS);
    return (hal_status == HAL_OK) ? CYZ_I2C_OK : CYZ_I2C_ERROR_BUS;
}

/** @brief 读取 CY-Z 最近一次 I2C 命令的状态。 */
CYZ_I2C_Result CYZ_I2C_ReadCommandStatus(uint8_t *status)
{
    HAL_StatusTypeDef hal_status;

    if (g_cyz_interface != CYZ_INTERFACE_I2C) {
        return CYZ_I2C_ERROR_INTERFACE;
    }
    if (status == 0) {
        return CYZ_I2C_ERROR_ARGUMENT;
    }
    hal_status = HAL_I2C_Mem_Read(CYZ_MPU_I2C_HANDLE,
                                  CYZ_I2C_DEVICE_ADDRESS,
                                  CYZ_I2C_REG_COMMAND_STATUS,
                                  I2C_MEMADD_SIZE_8BIT,
                                  status,
                                  1U,
                                  CYZ_I2C_TIMEOUT_MS);
    return (hal_status == HAL_OK) ? CYZ_I2C_OK : CYZ_I2C_ERROR_BUS;
}

/** @brief 通过 I2C 请求角度归零。 */
CYZ_I2C_Result CYZ_I2C_ZeroAngle(void)
{
    return CYZ_I2C_WriteCommand(CYZ_I2C_COMMAND_ZERO_ANGLE);
}

/** @brief 通过 I2C 请求在静止状态下重新估计零偏。 */
CYZ_I2C_Result CYZ_I2C_ReestimateBias(void)
{
    return CYZ_I2C_WriteCommand(CYZ_I2C_COMMAND_REBIAS);
}

#endif /* CYZ_USE_I2C */

/**
 * @brief 功能：将 printf 的单个字符重定向到调试串口。
 * @note 用法：初始化调试串口后可直接使用 printf() 输出。
 */
int fputc(int ch, FILE *stream)
{
    uint8_t byte;

    (void)stream;
    byte = (uint8_t)ch;
    (void)HAL_UART_Transmit(CYZ_MPU_PRINTF_UART_HANDLE,
                            &byte,
                            1U,
                            20);
    return ch;
}
