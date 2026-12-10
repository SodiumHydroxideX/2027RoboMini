#ifndef CY_Z_H
#define CY_Z_H

#include "main.h"
#include "usart.h"
#include "CY-Z_driver.h"
#include "stdio.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 下面的句柄和引脚都可以按工程实际配置修改。
 * 当前：USART3(PB10/PB11) 接陀螺仪模块，USART2(PD5/PD6) 接串口通信模块。
 * 如需 I2C 通道，见下面的 CYZ_USE_I2C 开关。
 */
#define CYZ_MPU_MODULE_UART_HANDLE   (&huart3)
#define CYZ_MPU_PRINTF_UART_HANDLE   (&huart2)

/*
 * I2C 通信为可选通道。
 * CubeMX 里启用 I2C1 后，把下面改成 1（或在 CMake 里加 -DCYZ_USE_I2C=1）即可
 * 编译进 I2C 相关代码；只走串口时保持 0，工程无需 i2c.c/i2c.h。
 */
#ifndef CYZ_USE_I2C
#define CYZ_USE_I2C 0
#endif

#if CYZ_USE_I2C
#include "i2c.h"

#define CYZ_MPU_I2C_HANDLE           (&hi2c1)
#define CYZ_MPU_I2C_SCL_GPIO_Port    GPIOB
#define CYZ_MPU_I2C_SCL_Pin          GPIO_PIN_6
#define CYZ_MPU_I2C_SDA_GPIO_Port    GPIOB
#define CYZ_MPU_I2C_SDA_Pin          GPIO_PIN_7
#endif

/* 需要 200 Hz 时改成 CYZ_RATE_200_HZ。 */
#define CYZ_MPU_UART_REPORT_RATE      CYZ_RATE_100_HZ

/* HAL 的设备地址参数需要把 7-bit 地址左移 1 位。 */
#define CYZ_I2C_ADDRESS_7BIT         0x42U
#define CYZ_I2C_DEVICE_ADDRESS       (CYZ_I2C_ADDRESS_7BIT << 1U)
#define CYZ_I2C_DATA_BLOCK_SIZE      20U
#define CYZ_I2C_TIMEOUT_MS           100U

#define CYZ_I2C_STATUS_DATA_VALID    0x0001U
#define CYZ_I2C_STATUS_CALIBRATED    0x0002U
#define CYZ_I2C_STATUS_ZERO_RATE     0x0004U
#define CYZ_I2C_STATUS_SENSOR_ERROR  0x0008U
#define CYZ_I2C_STATUS_OVERRUN       0x0010U

#define CYZ_I2C_COMMAND_ZERO_ANGLE   0x01U
#define CYZ_I2C_COMMAND_REBIAS       0x02U

/** CY-Z 通信接口选择；在 CYZ_Init() 中传入 UART 或 I2C。 */
typedef enum {
    CYZ_INTERFACE_NONE = 0,
    CYZ_INTERFACE_UART,
    CYZ_INTERFACE_I2C
} CYZ_Interface;

#if CYZ_USE_I2C

typedef enum {
    CYZ_I2C_OK = 0,
    CYZ_I2C_ERROR_INTERFACE,
    CYZ_I2C_ERROR_ARGUMENT,
    CYZ_I2C_ERROR_BUS,
    CYZ_I2C_ERROR_IDENTITY,
    CYZ_I2C_ERROR_VERSION,
    CYZ_I2C_ERROR_CRC,
    CYZ_I2C_ERROR_DATA_INVALID
} CYZ_I2C_Result;

typedef struct {
    uint16_t status;
    uint16_t data_sequence;
    uint16_t sample_hz;
    int32_t angle_cdeg;
    int32_t gyro_cdps;
    int16_t temp_centi_c;
    float angle_deg;
    float gyro_dps;
    float temp_c;
} CYZ_I2C_Data;

#endif /* CYZ_USE_I2C */

extern CYZ_Handle g_cyz;
extern CYZ_Interface g_cyz_interface;

/**
 * @brief 选择通信接口并初始化 CY-Z。
 * @param interface CYZ_INTERFACE_UART 使用串口；CYZ_INTERFACE_I2C 使用 I2C。
 * @note 用法：先初始化对应的 STM32 外设，再调用一次。选 I2C 后不要调用串口专用接口。
 */
HAL_StatusTypeDef CYZ_Init(CYZ_Interface interface);

/** @brief 使用指定接口读取角度和角速度，接口改变时自动切换。 */
HAL_StatusTypeDef CYZ_ReadAngle(CYZ_Interface interface,
                                float *angle, float *gyro);

/** @brief 处理串口循环 DMA 新收到的数据。 */
void CYZ_UART_DMA_Process(void);

/**
 * @brief 功能：转交 HAL 串口接收完成事件并继续接收。
 * @note 用法：在 HAL_UART_RxCpltCallback() 中传入对应串口句柄。
 */
void CYZ_UART_RxCpltCallback(UART_HandleTypeDef *huart);
/**
 * @brief 功能：处理 CY-Z 串口错误并复位接收解析状态。
 * @note 用法：在底层串口错误回调或错误中断中调用。
 */
void CYZ_UART_ErrorCallback(UART_HandleTypeDef *huart);

/* Latest valid telemetry values. */
/**
 * @brief 功能：判断是否已经收到有效遥测数据。
 * @note 用法：读取角度或角速度前调用，返回非 0 表示数据有效。
 */
uint8_t CYZ_HasTelemetry(void);
/**
 * @brief 功能：读取最近一帧遥测数据的序号。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
uint16_t CYZ_GetSequence(void);
/**
 * @brief 功能：读取最近一帧的积分角度，单位为度。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
float CYZ_GetAngleDeg(void);
/**
 * @brief 功能：读取最近一帧的角速度，单位为度每秒。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
float CYZ_GetGyroDps(void);

/* Results are returned asynchronously through g_cyz.latest_frame. */
/**
 * @brief 功能：向模块发送角度归零命令。
 * @note 用法：模块保持静止时调用，并通过最新 ACK 判断执行结果。
 */
HAL_StatusTypeDef CYZ_ZeroAngle(void);
/**
 * @brief 功能：向模块发送零偏重新估计命令。
 * @note 用法：模块保持静止时调用，并等待最新 ACK。
 */
HAL_StatusTypeDef CYZ_ReestimateBias(void);
/**
 * @brief 功能：查询模块当前遥测上报频率。
 * @note 用法：初始化后调用，并从最新 ACK 的结果字段读取频率。
 */
HAL_StatusTypeDef CYZ_GetReportRate(void);
/**
 * @brief 功能：设置模块的遥测上报频率。
 * @note 用法：传入 CYZ_ReportRate 枚举值，并检查发送状态及最新 ACK。
 */
HAL_StatusTypeDef CYZ_SetReportRate(CYZ_ReportRate rate);
/**
 * @brief 功能：请求模块返回一帧遥测数据。
 * @note 用法：模块处于查询模式时调用。
 */
HAL_StatusTypeDef CYZ_QueryTelemetry(void);
/**
 * @brief 功能：启动角速度比例因子校准。
 * @note 用法：模块静止时传入 1、2、3 或 6 圈，并按 ACK 提示操作。
 */
HAL_StatusTypeDef CYZ_StartScaleCalibration(uint8_t turns);
/**
 * @brief 功能：结束比例因子校准并请求保存结果。
 * @note 用法：完成指定圈数并静止后调用。
 */
HAL_StatusTypeDef CYZ_FinishScaleCalibration(void);
/**
 * @brief 功能：取消当前比例因子校准。
 * @note 用法：需要中止校准流程时调用。
 */
HAL_StatusTypeDef CYZ_CancelScaleCalibration(void);
/**
 * @brief 功能：查询模块当前角速度比例因子。
 * @note 用法：调用后从 g_cyz.latest_frame.data.scale 读取响应。
 */
HAL_StatusTypeDef CYZ_GetScaleFactor(void);
/**
 * @brief 功能：命令模块进入 Bootloader 升级模式。
 * @note 用法：准备开始固件升级时调用，并等待模块复位后的心跳帧。
 */
HAL_StatusTypeDef CYZ_EnterBootloader(void);

#if CYZ_USE_I2C

/**
 * @brief 通过 I2C 读取并校验完整的 CY-Z 数据块。
 * @param data 输出状态、序号、采样率、角度、角速度和温度。
 * @return CYZ_I2C_OK 表示身份、版本、CRC 和 DATA_VALID 均通过。
 * @note I2C 初始化后调用；SCL/SDA 必须外接上拉电阻。
 */
CYZ_I2C_Result CYZ_I2C_ReadData(CYZ_I2C_Data *data);

/**
 * @brief 通过 I2C 写入 CY-Z 命令寄存器。
 * @param command 仅允许 CYZ_I2C_COMMAND_ZERO_ANGLE 或 CYZ_I2C_COMMAND_REBIAS。
 * @return CYZ_I2C_OK 表示总线写入完成；执行结果还需查询命令状态。
 */
CYZ_I2C_Result CYZ_I2C_WriteCommand(uint8_t command);

/**
 * @brief 读取最近一次 I2C 命令的执行状态。
 * @param status 输出 0=成功、1=忙、2=参数错误、3=设备未静止、4=失败。
 */
CYZ_I2C_Result CYZ_I2C_ReadCommandStatus(uint8_t *status);

/** @brief 通过 I2C 请求角度归零，随后应轮询 CYZ_I2C_ReadCommandStatus()。 */
CYZ_I2C_Result CYZ_I2C_ZeroAngle(void);

/** @brief 通过 I2C 请求零偏重估，模块静止时调用，执行约需 2 秒。 */
CYZ_I2C_Result CYZ_I2C_ReestimateBias(void);

#endif /* CYZ_USE_I2C */

#ifdef __cplusplus
}
#endif

#endif
