#include "BMI088driver.h"
#include "BMI088reg.h"
#include "BMI088Middleware.h"
#include "spi.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

volatile bmi088_diag_t bmi088_diag;
float BMI088_ACCEL_SEN = BMI088_ACCEL_3G_SEN;
float BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;

#define BMI088_accel_write_single_reg(reg, data) \
    {                                            \
        BMI088_ACCEL_NS_L();                     \
        BMI088_write_single_reg((reg), (data));  \
        BMI088_ACCEL_NS_H();                     \
    }
#define BMI088_accel_read_single_reg(reg, data) \
    {                                           \
        BMI088_ACCEL_NS_L();                    \
        BMI088_read_write_byte((reg) | 0x80);   \
        BMI088_read_write_byte(0x55);           \
        (data) = BMI088_read_write_byte(0x55);  \
        BMI088_ACCEL_NS_H();                    \
    }

#define BMI088_gyro_write_single_reg(reg, data) \
    {                                           \
        BMI088_GYRO_NS_L();                     \
        BMI088_write_single_reg((reg), (data)); \
        BMI088_GYRO_NS_H();                     \
    }
#define BMI088_gyro_read_single_reg(reg, data)  \
    {                                           \
        BMI088_GYRO_NS_L();                     \
        BMI088_read_single_reg((reg), &(data)); \
        BMI088_GYRO_NS_H();                     \
    }

static void BMI088_write_single_reg(uint8_t reg, uint8_t data);
static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data);
static uint8_t bmi088_accel_init(void);
static uint8_t bmi088_gyro_init(void);

/**
************************************************************************
* @brief:      	write_BMI088_accel_reg_data_error_init(void)
* @param:       void
* @retval:     	void
* @details:    	BMI088加速度传感器寄存器数据写入错误处理初始化
************************************************************************
**/
static uint8_t write_BMI088_accel_reg_data_error[BMI088_WRITE_ACCEL_REG_NUM][3] =
    {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088_ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088_ACC_PWR_CONF_ERROR},
        {BMI088_ACC_CONF,  BMI088_ACC_NORMAL| BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, BMI088_ACC_CONF_ERROR},
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, BMI088_ACC_RANGE_ERROR},
        {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, BMI088_INT1_IO_CTRL_ERROR},
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}

};
/**
************************************************************************
* @brief:      	write_BMI088_gyro_reg_data_error_init(void)
* @param:       void
* @retval:     	void
* @details:    	BMI088陀螺仪传感器寄存器数据写入错误处理初始化
************************************************************************
**/
static uint8_t write_BMI088_gyro_reg_data_error[BMI088_WRITE_GYRO_REG_NUM][3] =
    {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, BMI088_GYRO_BANDWIDTH_ERROR},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}

};
/**
************************************************************************
* @brief:      	BMI088_init(void)
* @param:       void
* @retval:     	uint8_t - 错误代码
* @details:    	BMI088传感器初始化函数，包括GPIO和SPI初始化，以及加速度和陀螺仪的初始化
************************************************************************
**/
uint8_t BMI088_init(void)
{
    ++bmi088_diag.attempts;
    // GPIO and SPI  Init .
    BMI088_GPIO_init();
    BMI088_com_init();

    bmi088_diag.accel_error = bmi088_accel_init();
    bmi088_diag.gyro_error = bmi088_gyro_init();
    return bmi088_diag.accel_error | bmi088_diag.gyro_error;
}
/**
************************************************************************
* @brief:      	bmi088_accel_init(void)
* @param:       void
* @retval:     	uint8_t - 错误代码
* @details:    	BMI088加速度传感器初始化函数，包括通信检查、软件复位、配置寄存器写入及检查
************************************************************************
**/
uint8_t bmi088_accel_init(void)
{
    uint8_t res = 0;
    uint8_t write_reg_num = 0;

    //check commiunication
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    //accel software reset
    BMI088_accel_write_single_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    BMI088_delay_ms(BMI088_LONG_DELAY_TIME);

    //check commiunication is normal after reset
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    // check the "who am I"
    bmi088_diag.accel_id = res;
    if (res != BMI088_ACC_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    //set accel sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_ACCEL_REG_NUM; write_reg_num++)
    {
        BMI088_accel_write_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], write_BMI088_accel_reg_data_error[write_reg_num][1]);
        BMI088_delay_ms(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_accel_read_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        if (res != write_BMI088_accel_reg_data_error[write_reg_num][1])
        {
            return write_BMI088_accel_reg_data_error[write_reg_num][2];
        }
		
    }
    return BMI088_NO_ERROR;
}
/**
************************************************************************
* @brief:      	bmi088_gyro_init(void)
* @param:       void
* @retval:     	uint8_t - 错误代码
* @details:    	BMI088陀螺仪传感器初始化函数，包括通信检查、软件复位、配置寄存器写入及检查
************************************************************************
**/
uint8_t bmi088_gyro_init(void)
{
    uint8_t write_reg_num = 0;
    uint8_t res = 0;

    //check commiunication
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    //reset the gyro sensor
    BMI088_gyro_write_single_reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    BMI088_delay_ms(BMI088_LONG_DELAY_TIME);
    //check commiunication is normal after reset
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    // check the "who am I"
    bmi088_diag.gyro_id = res;
    if (res != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    //set gyro sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_GYRO_REG_NUM; write_reg_num++)
    {

        BMI088_gyro_write_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], write_BMI088_gyro_reg_data_error[write_reg_num][1]);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_gyro_read_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        if (res != write_BMI088_gyro_reg_data_error[write_reg_num][1])
        {
            return write_BMI088_gyro_reg_data_error[write_reg_num][2];
        }
    }

    return BMI088_NO_ERROR;
}

/* The EXTI and SPI2 IRQs have equal priority. Only one CS may be low.
 * Both DMA IRQs run first so HAL has released both streams at SPI EOT. */
enum { STOPPED, IDLE, READ_ACCEL, READ_TEMP, READ_GYRO };
static volatile uint8_t transfer = STOPPED;
static volatile uint16_t pending_pins;

/* DMA1/2 cannot access DTCM. Each buffer owns a complete M7 cache line. */
__attribute__((section(".AXI_SRAM"), aligned(32))) static uint8_t tx[32];
__attribute__((section(".AXI_SRAM"), aligned(32))) static uint8_t rx[32];

typedef struct {
    uint8_t accel[6], temp[2], gyro[6];
    uint8_t accel_valid, gyro_id;
    TickType_t accel_tick, gyro_tick;
} raw_sample_t;

static raw_sample_t latest;
static QueueHandle_t samples;
#define SAMPLE_TIMEOUT pdMS_TO_TICKS(5)

static void deselect(void)
{
    BMI088_ACCEL_NS_H();
    BMI088_GYRO_NS_H();
}

static void publish_from_isr(void)
{
    BaseType_t wake = pdFALSE;
    xQueueOverwriteFromISR(samples, &latest, &wake);
    portYIELD_FROM_ISR(wake);
}

static void fail_from_isr(void)
{
    transfer = STOPPED;
    deselect();
    ++bmi088_diag.spi_errors;
    latest.accel_valid = 0;
    publish_from_isr();
}

static void start_transfer(uint8_t kind, uint8_t reg, uint16_t length)
{
    transfer = kind;
    tx[0] = reg | 0x80U;
    SCB_CleanDCache_by_Addr(tx, sizeof(tx));
    SCB_InvalidateDCache_by_Addr(rx, sizeof(rx));
    if (kind == READ_GYRO)
        BMI088_GYRO_NS_L();
    else
        BMI088_ACCEL_NS_L();

    if (HAL_SPI_TransmitReceive_DMA(&hspi2, tx, rx, length) != HAL_OK)
        fail_from_isr();
}

static void service_pending(void)
{
    /* Coalesce repeated edges while busy. A simultaneous accel update
     * should be available to the gyro frame that wakes the 1 kHz EKF. */
    if (pending_pins & ACC_INT_Pin)
    {
        pending_pins &= ~ACC_INT_Pin;
        start_transfer(READ_ACCEL, BMI088_ACCEL_XOUT_L, 8);
    }
    else if (pending_pins & GYRO_INT_Pin)
    {
        pending_pins &= ~GYRO_INT_Pin;
        start_transfer(READ_GYRO, BMI088_GYRO_CHIP_ID, 9);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (transfer == STOPPED || (pin != ACC_INT_Pin && pin != GYRO_INT_Pin))
        return;

    pending_pins |= pin;
    if (transfer == IDLE)
        service_pending();
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi2 || transfer == STOPPED || transfer == IDLE)
        return;

    deselect();
    SCB_InvalidateDCache_by_Addr(rx, sizeof(rx));
    switch (transfer)
    {
        case READ_ACCEL:
            /* Accel SPI reads include a dummy byte after the address. */
            memcpy(latest.accel, rx + 2, sizeof(latest.accel));
            start_transfer(READ_TEMP, BMI088_TEMP_M, 4);
            return;
        case READ_TEMP:
            memcpy(latest.temp, rx + 2, sizeof(latest.temp));
            latest.accel_tick = xTaskGetTickCountFromISR();
            latest.accel_valid = 1;
            ++bmi088_diag.accel_frames;
            break;
        case READ_GYRO:
            /* Gyro burst starts at CHIP_ID (0x00), then XYZ at 0x02. */
            latest.gyro_id = rx[1];
            memcpy(latest.gyro, rx + 3, sizeof(latest.gyro));
            latest.gyro_tick = xTaskGetTickCountFromISR();
            if (latest.gyro_tick - latest.accel_tick > SAMPLE_TIMEOUT)
                latest.accel_valid = 0;
            ++bmi088_diag.gyro_frames;
            publish_from_isr();
            break;
    }
    transfer = IDLE;
    service_pending();
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi2 && transfer != STOPPED)
        fail_from_isr();
}

void BMI088_start_dma(void)
{
    static StaticQueue_t queue;
    static uint8_t storage[sizeof(raw_sample_t)];
    samples = xQueueCreateStatic(1, sizeof(raw_sample_t), storage, &queue);
    memset(tx, 0x55, sizeof(tx));

    taskENTER_CRITICAL();
    transfer = IDLE;
    /* An active-low DRDY may already be asserted after register setup. */
    if (HAL_GPIO_ReadPin(ACC_INT_GPIO_Port, ACC_INT_Pin) == GPIO_PIN_RESET)
        __HAL_GPIO_EXTI_GENERATE_SWIT(ACC_INT_Pin);
    if (HAL_GPIO_ReadPin(GYRO_INT_GPIO_Port, GYRO_INT_Pin) == GPIO_PIN_RESET)
        __HAL_GPIO_EXTI_GENERATE_SWIT(GYRO_INT_Pin);
    taskEXIT_CRITICAL();
}

static void recover_stream(DMA_HandleTypeDef *stream)
{
    /* SPI_CloseTransfer can clear the request before HAL_SPI_Abort sees it. */
    if (HAL_DMA_GetState(stream) == HAL_DMA_STATE_BUSY)
        HAL_DMA_Abort(stream);
    if (HAL_DMA_GetState(stream) == HAL_DMA_STATE_ERROR)
        HAL_DMA_Init(stream);
}

static void recover_dma(void)
{
    /* HAL abort may block. Keep it in task context with new starts gated. */
    transfer = STOPPED;
    deselect();
    HAL_StatusTypeDef status = HAL_SPI_Abort(&hspi2);
    recover_stream(hspi2.hdmarx);
    recover_stream(hspi2.hdmatx);

    xQueueReset(samples);
    /* A failed abort keeps DRDY gated until the next timeout retries recovery. */
    if (status != HAL_OK || HAL_DMA_GetState(hspi2.hdmarx) != HAL_DMA_STATE_READY ||
        HAL_DMA_GetState(hspi2.hdmatx) != HAL_DMA_STATE_READY)
        return;

    taskENTER_CRITICAL();
    latest.accel_valid = 0;
    pending_pins = 0;
    transfer = IDLE;
    taskEXIT_CRITICAL();
}

static void decode_axes(const uint8_t *bytes, float scale, float axes[3])
{
    for (unsigned i = 0; i < 3; ++i)
    {
        int16_t value = (int16_t)(bytes[2 * i] | ((uint16_t)bytes[2 * i + 1] << 8));
        axes[i] = value * scale;
    }
}

uint8_t BMI088_wait_sample(bmi088_real_data_t *sample)
{
    raw_sample_t frame;
    if (xQueueReceive(samples, &frame, SAMPLE_TIMEOUT) != pdPASS)
    {
        ++bmi088_diag.timeouts;
        recover_dma();
        return 0;
    }
    if (transfer == STOPPED)
    {
        recover_dma();
        return 0;
    }

    /* The 800 Hz accelerometer is held between its own DRDY edges. */
    TickType_t now = xTaskGetTickCount();
    if (!frame.accel_valid || frame.gyro_id != BMI088_GYRO_CHIP_ID_VALUE ||
        now - frame.accel_tick > SAMPLE_TIMEOUT || now - frame.gyro_tick > SAMPLE_TIMEOUT)
        return 0;

    decode_axes(frame.accel, BMI088_ACCEL_SEN, sample->accel);
    decode_axes(frame.gyro, BMI088_GYRO_SEN, sample->gyro);
    int16_t temp = (int16_t)((frame.temp[0] << 3) | (frame.temp[1] >> 5));
    if (temp > 1023)
        temp -= 2048;
    sample->temp = temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    return 1;
}

static void BMI088_write_single_reg(uint8_t reg, uint8_t data)
{
    BMI088_read_write_byte(reg);
    BMI088_read_write_byte(data);
}

static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data)
{
    BMI088_read_write_byte(reg | 0x80);
    *return_data = BMI088_read_write_byte(0x55);
}
