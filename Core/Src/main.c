/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32L412 + TMAG5170 synchronized with ALERT
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
    uint32_t sequence;
} TMAG_Measurement;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define TMAG_REG_DEVICE_CONFIG     0x00U
#define TMAG_REG_SENSOR_CONFIG     0x01U
#define TMAG_REG_ALERT_CONFIG      0x03U
#define TMAG_REG_X_RESULT          0x09U
#define TMAG_REG_Y_RESULT          0x0AU
#define TMAG_REG_Z_RESULT          0x0BU

#define TMAG_SPI_TIMEOUT_MS        100U
#define TMAG_SENSOR_CONFIG_VALUE   0x01EAU
#define TMAG_ALERT_CONFIG_VALUE    0x0100U
#define TMAG_DEVICE_CONFIG_VALUE   0x5020U

#define TMAG_QUEUE_CAPACITY         64U
#define TMAG_COMMAND_BUFFER_SIZE     48U
#define TMAG_UART_TX_TIMEOUT_MS      20U
#define TMAG_KEEP_EVERY_NTH_ALERT       2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
volatile uint32_t tmag_pending_alerts = 0U;
volatile uint32_t tmag_alert_count = 0U;

volatile int16_t magnetic_x_raw = 0;
volatile int16_t magnetic_y_raw = 0;
volatile int16_t magnetic_z_raw = 0;

volatile float magnetic_x_mT = 0.0f;
volatile float magnetic_y_mT = 0.0f;
volatile float magnetic_z_mT = 0.0f;

volatile uint8_t tmag_error = 0U;
volatile uint32_t tmag_sample_count = 0U;
volatile uint32_t tmag_transmitted_count = 0U;
volatile uint32_t tmag_queue_overflow_count = 0U;
volatile uint32_t tmag_uart_error_count = 0U;
volatile uint32_t tmag_spi_error_count = 0U;
volatile uint32_t tmag_discarded_pending_count = 0U;
volatile uint32_t tmag_skipped_alert_count = 0U;

static volatile uint8_t measurement_active = 0U;
static uint8_t measurement_finishing = 0U;
static uint8_t tmag_alert_decimation_counter = 0U;
static uint32_t measurement_start_tick = 0U;
static uint32_t measurement_duration_ms = 0U;

static char command_buffer[TMAG_COMMAND_BUFFER_SIZE];
static uint16_t command_length = 0U;

static TMAG_Measurement tmag_queue[TMAG_QUEUE_CAPACITY];
static uint16_t tmag_queue_head = 0U;
static uint16_t tmag_queue_tail = 0U;
static uint16_t tmag_queue_count = 0U;

volatile uint16_t sensor_config = 0U;
volatile uint16_t alert_config = 0U;
volatile uint16_t device_config = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM6_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef TMAG5170_Transfer(const uint8_t tx[4], uint8_t rx[4]);
static HAL_StatusTypeDef TMAG5170_SendFrame(uint32_t frame, uint32_t *response);
static HAL_StatusTypeDef TMAG5170_WriteRegister(uint8_t address, uint16_t value);
static HAL_StatusTypeDef TMAG5170_ReadRegister(uint8_t address, uint16_t *value);
static HAL_StatusTypeDef TMAG5170_Init(void);
static HAL_StatusTypeDef TMAG5170_ReadXYZ(void);
static float TMAG5170_RawToMilliTesla(int16_t raw);
static uint8_t TMAG_TakePendingAlert(void);
static uint8_t TMAG_QueuePush(const TMAG_Measurement *measurement);
static uint8_t TMAG_QueuePeek(TMAG_Measurement *measurement);
static void TMAG_QueuePop(void);
static HAL_StatusTypeDef TMAG_SendMeasurement(const TMAG_Measurement *measurement);
static void TMAG_ResetAcquisitionState(void);
static void TMAG_StartMeasurement(uint32_t duration_ms);
static void TMAG_StopMeasurement(void);
static void TMAG_ProcessSerialCommands(void);
static void TMAG_ProcessCommand(const char *command);
static HAL_StatusTypeDef TMAG_SendText(const char *text);
static void TMAG_SendFinalStats(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static HAL_StatusTypeDef TMAG5170_Transfer(const uint8_t tx[4], uint8_t rx[4])
{
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(TMAG_CS_GPIO_Port, TMAG_CS_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, 4U, TMAG_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(TMAG_CS_GPIO_Port, TMAG_CS_Pin, GPIO_PIN_SET);

    return status;
}

static HAL_StatusTypeDef TMAG5170_SendFrame(uint32_t frame, uint32_t *response)
{
    uint8_t tx[4];
    uint8_t rx[4] = {0};

    tx[0] = (uint8_t)(frame >> 24);
    tx[1] = (uint8_t)(frame >> 16);
    tx[2] = (uint8_t)(frame >> 8);
    tx[3] = (uint8_t)frame;

    HAL_StatusTypeDef status = TMAG5170_Transfer(tx, rx);

    if ((status == HAL_OK) && (response != NULL))
    {
        *response = ((uint32_t)rx[0] << 24) |
                    ((uint32_t)rx[1] << 16) |
                    ((uint32_t)rx[2] << 8) |
                    ((uint32_t)rx[3]);
    }

    return status;
}

static HAL_StatusTypeDef TMAG5170_WriteRegister(uint8_t address, uint16_t value)
{
    uint8_t tx[4];
    uint8_t rx[4] = {0};

    tx[0] = address & 0x7FU;
    tx[1] = (uint8_t)(value >> 8);
    tx[2] = (uint8_t)value;
    tx[3] = 0x00U;

    return TMAG5170_Transfer(tx, rx);
}

static HAL_StatusTypeDef TMAG5170_ReadRegister(uint8_t address, uint16_t *value)
{
    uint8_t tx[4];
    uint8_t rx[4] = {0};

    if (value == NULL)
    {
        return HAL_ERROR;
    }

    tx[0] = 0x80U | (address & 0x7FU);
    tx[1] = 0x00U;
    tx[2] = 0x00U;
    tx[3] = 0x00U;

    HAL_StatusTypeDef status = TMAG5170_Transfer(tx, rx);

    if (status == HAL_OK)
    {
        *value = ((uint16_t)rx[1] << 8) | rx[2];
    }

    return status;
}

static HAL_StatusTypeDef TMAG5170_Init(void)
{
    uint32_t response = 0U;
    uint16_t verify = 0U;

    if (TMAG5170_SendFrame(0x0F000407UL, &response) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(1);

    if (TMAG5170_WriteRegister(TMAG_REG_SENSOR_CONFIG, TMAG_SENSOR_CONFIG_VALUE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (TMAG5170_WriteRegister(TMAG_REG_ALERT_CONFIG, TMAG_ALERT_CONFIG_VALUE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (TMAG5170_WriteRegister(TMAG_REG_DEVICE_CONFIG, TMAG_DEVICE_CONFIG_VALUE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(10);

    if (TMAG5170_ReadRegister(TMAG_REG_SENSOR_CONFIG, &verify) != HAL_OK)
    {
        return HAL_ERROR;
    }
    sensor_config = verify;
    if ((verify & 0x03FFU) != TMAG_SENSOR_CONFIG_VALUE)
    {
        return HAL_ERROR;
    }

    if (TMAG5170_ReadRegister(TMAG_REG_ALERT_CONFIG, &verify) != HAL_OK)
    {
        return HAL_ERROR;
    }
    alert_config = verify;
    if ((verify & 0x0100U) == 0U)
    {
        return HAL_ERROR;
    }

    if (TMAG5170_ReadRegister(TMAG_REG_DEVICE_CONFIG, &verify) != HAL_OK)
    {
        return HAL_ERROR;
    }
    device_config = verify;
    if ((verify & 0x7030U) != (TMAG_DEVICE_CONFIG_VALUE & 0x7030U))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

static HAL_StatusTypeDef TMAG5170_ReadXYZ(void)
{
    uint16_t value;

    if (TMAG5170_ReadRegister(TMAG_REG_X_RESULT, &value) != HAL_OK)
    {
        return HAL_ERROR;
    }
    magnetic_x_raw = (int16_t)value;

    if (TMAG5170_ReadRegister(TMAG_REG_Y_RESULT, &value) != HAL_OK)
    {
        return HAL_ERROR;
    }
    magnetic_y_raw = (int16_t)value;

    if (TMAG5170_ReadRegister(TMAG_REG_Z_RESULT, &value) != HAL_OK)
    {
        return HAL_ERROR;
    }
    magnetic_z_raw = (int16_t)value;

    return HAL_OK;
}

static float TMAG5170_RawToMilliTesla(int16_t raw)
{
    return (float)raw / 326.0f;
}

static uint8_t TMAG_TakePendingAlert(void)
{
    uint8_t available = 0U;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (tmag_pending_alerts > 0U)
    {
        tmag_pending_alerts--;
        available = 1U;
    }

    if (primask == 0U)
    {
        __enable_irq();
    }

    return available;
}

static uint8_t TMAG_QueuePush(const TMAG_Measurement *measurement)
{
    if ((measurement == NULL) || (tmag_queue_count >= TMAG_QUEUE_CAPACITY))
    {
        return 0U;
    }

    tmag_queue[tmag_queue_head] = *measurement;
    tmag_queue_head++;

    if (tmag_queue_head >= TMAG_QUEUE_CAPACITY)
    {
        tmag_queue_head = 0U;
    }

    tmag_queue_count++;
    return 1U;
}

static uint8_t TMAG_QueuePeek(TMAG_Measurement *measurement)
{
    if ((measurement == NULL) || (tmag_queue_count == 0U))
    {
        return 0U;
    }

    *measurement = tmag_queue[tmag_queue_tail];
    return 1U;
}

static void TMAG_QueuePop(void)
{
    if (tmag_queue_count == 0U)
    {
        return;
    }

    tmag_queue_tail++;

    if (tmag_queue_tail >= TMAG_QUEUE_CAPACITY)
    {
        tmag_queue_tail = 0U;
    }

    tmag_queue_count--;
}

static HAL_StatusTypeDef TMAG_SendMeasurement(const TMAG_Measurement *measurement)
{
    char uart_buffer[64];
    int uart_length;
    HAL_StatusTypeDef status;

    if (measurement == NULL)
    {
        return HAL_ERROR;
    }

    uart_length = snprintf(
        uart_buffer,
        sizeof(uart_buffer),
        "%lu,%d,%d,%d\r\n",
        (unsigned long)measurement->sequence,
        (int)measurement->x,
        (int)measurement->y,
        (int)measurement->z
    );

    if ((uart_length <= 0) ||
        (uart_length >= (int)sizeof(uart_buffer)))
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(REDE_GPIO_Port, REDE_Pin, GPIO_PIN_SET);

    status = HAL_UART_Transmit(
        &huart1,
        (uint8_t *)uart_buffer,
        (uint16_t)uart_length,
        TMAG_UART_TX_TIMEOUT_MS
    );

    HAL_GPIO_WritePin(REDE_GPIO_Port, REDE_Pin, GPIO_PIN_RESET);

    return status;
}


static HAL_StatusTypeDef TMAG_SendText(const char *text)
{
    size_t length;

    if (text == NULL)
    {
        return HAL_ERROR;
    }

    length = strlen(text);
    if (length > 0xFFFFU)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(REDE_GPIO_Port, REDE_Pin, GPIO_PIN_SET);
    HAL_StatusTypeDef status = HAL_UART_Transmit(
        &huart1,
        (uint8_t *)text,
        (uint16_t)length,
        TMAG_UART_TX_TIMEOUT_MS
    );
    HAL_GPIO_WritePin(REDE_GPIO_Port, REDE_Pin, GPIO_PIN_RESET);

    if (status != HAL_OK)
    {
        tmag_uart_error_count++;
    }

    return status;
}

static void TMAG_ResetAcquisitionState(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    tmag_pending_alerts = 0U;
    tmag_alert_count = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }

    tmag_sample_count = 0U;
    tmag_transmitted_count = 0U;
    tmag_queue_overflow_count = 0U;
    tmag_uart_error_count = 0U;
    tmag_spi_error_count = 0U;
    tmag_discarded_pending_count = 0U;
    tmag_skipped_alert_count = 0U;
    tmag_alert_decimation_counter = 0U;
    tmag_error = 0U;

    tmag_queue_head = 0U;
    tmag_queue_tail = 0U;
    tmag_queue_count = 0U;
}

static void TMAG_StartMeasurement(uint32_t duration_ms)
{
    char response[64];

    if (duration_ms == 0U)
    {
        (void)TMAG_SendText("ERROR,duration_must_be_greater_than_zero\r\n");
        return;
    }

    TMAG_ResetAcquisitionState();
    measurement_duration_ms = duration_ms;
    measurement_start_tick = HAL_GetTick();
    measurement_finishing = 0U;
    measurement_active = 1U;

    (void)snprintf(response, sizeof(response), "STARTED,%lu\r\n",
                   (unsigned long)measurement_duration_ms);
    (void)TMAG_SendText(response);
}

static void TMAG_StopMeasurement(void)
{
    uint32_t primask;

    if (measurement_active == 0U)
    {
        return;
    }

    measurement_active = 0U;
    measurement_finishing = 1U;

    primask = __get_PRIMASK();
    __disable_irq();
    tmag_discarded_pending_count = tmag_pending_alerts;
    tmag_pending_alerts = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static void TMAG_SendFinalStats(void)
{
    char response[192];
    uint32_t elapsed_ms = HAL_GetTick() - measurement_start_tick;

    (void)snprintf(
        response,
        sizeof(response),
        "END,duration_ms=%lu,elapsed_ms=%lu,alerts=%lu,samples=%lu,transmitted=%lu,"
        "skipped=%lu,queue_overflows=%lu,spi_errors=%lu,uart_errors=%lu,discarded_pending=%lu\r\n",
        (unsigned long)measurement_duration_ms,
        (unsigned long)elapsed_ms,
        (unsigned long)tmag_alert_count,
        (unsigned long)tmag_sample_count,
        (unsigned long)tmag_transmitted_count,
        (unsigned long)tmag_skipped_alert_count,
        (unsigned long)tmag_queue_overflow_count,
        (unsigned long)tmag_spi_error_count,
        (unsigned long)tmag_uart_error_count,
        (unsigned long)tmag_discarded_pending_count
    );

    (void)TMAG_SendText(response);
    measurement_finishing = 0U;
}

static void TMAG_ProcessCommand(const char *command)
{
    char *end_pointer;
    unsigned long duration_ms;

    if (command == NULL)
    {
        return;
    }

    if (strncmp(command, "START,", 6U) == 0)
    {
        duration_ms = strtoul(&command[6], &end_pointer, 10);
        if ((*end_pointer != '\0') || (duration_ms == 0UL) ||
            (duration_ms > 0xFFFFFFFFUL))
        {
            (void)TMAG_SendText("ERROR,invalid_duration\r\n");
            return;
        }

        if ((measurement_active != 0U) || (measurement_finishing != 0U))
        {
            (void)TMAG_SendText("ERROR,busy\r\n");
            return;
        }

        TMAG_StartMeasurement((uint32_t)duration_ms);
    }
    else if (strcmp(command, "STOP") == 0)
    {
        TMAG_StopMeasurement();
    }
    else if (strcmp(command, "PING") == 0)
    {
        (void)TMAG_SendText("PONG\r\n");
    }
    else
    {
        (void)TMAG_SendText("ERROR,unknown_command\r\n");
    }
}

static void TMAG_ProcessSerialCommands(void)
{
    uint8_t received_byte;

    while (HAL_UART_Receive(&huart1, &received_byte, 1U, 0U) == HAL_OK)
    {
        if ((received_byte == '\r') || (received_byte == '\n'))
        {
            if (command_length > 0U)
            {
                command_buffer[command_length] = '\0';
                TMAG_ProcessCommand(command_buffer);
                command_length = 0U;
            }
        }
        else if (command_length < (TMAG_COMMAND_BUFFER_SIZE - 1U))
        {
            command_buffer[command_length] = (char)received_byte;
            command_length++;
        }
        else
        {
            command_length = 0U;
            (void)TMAG_SendText("ERROR,command_too_long\r\n");
        }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
   HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM6_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(TMAG_CS_GPIO_Port, TMAG_CS_Pin, GPIO_PIN_SET);
  HAL_Delay(10);

  if (TMAG5170_Init() != HAL_OK)
  {
      tmag_error = 1U;
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  }
  else
  {
      tmag_error = 0U;
      (void)TMAG_SendText("READY\r\n");
  }

  /* TIM6 is not started. PB0 ALERT controls sampling. */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    TMAG_ProcessSerialCommands();

    if ((measurement_active != 0U) &&
        ((HAL_GetTick() - measurement_start_tick) >= measurement_duration_ms))
    {
        TMAG_StopMeasurement();
    }

    /* Consume at most one sensor ALERT per loop. Keep one and intentionally
       skip the next, reducing the stored sample rate by a factor of two. */
    if ((measurement_active != 0U) && (TMAG_TakePendingAlert() != 0U))
    {
        tmag_alert_decimation_counter++;

        if (tmag_alert_decimation_counter >= TMAG_KEEP_EVERY_NTH_ALERT)
        {
            tmag_alert_decimation_counter = 0U;
            tmag_skipped_alert_count++;
        }
        else
        {
            TMAG_Measurement measurement;

            if (TMAG5170_ReadXYZ() == HAL_OK)
            {
                magnetic_x_mT = TMAG5170_RawToMilliTesla(magnetic_x_raw);
                magnetic_y_mT = TMAG5170_RawToMilliTesla(magnetic_y_raw);
                magnetic_z_mT = TMAG5170_RawToMilliTesla(magnetic_z_raw);

                /* Sequence IDs count only stored samples. Intentional skips
                   therefore do not appear as missing records on the PC. */
                tmag_sample_count++;

                measurement.x = magnetic_x_raw;
                measurement.y = magnetic_y_raw;
                measurement.z = magnetic_z_raw;
                measurement.sequence = tmag_sample_count;

                if (TMAG_QueuePush(&measurement) == 0U)
                {
                    tmag_queue_overflow_count++;
                    tmag_error = 5U;
                }
                else
                {
                    tmag_error = 0U;
                }

                HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            }
            else
            {
                tmag_spi_error_count++;
                tmag_error = 2U;
                HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
            }
        }
    }

    /* Drain one queued record on every loop pass, including passes that also
       handled an ALERT. This prevents sampling from starving UART output. */
    {
        TMAG_Measurement measurement;

        if (TMAG_QueuePeek(&measurement) != 0U)
        {
            if (TMAG_SendMeasurement(&measurement) == HAL_OK)
            {
                TMAG_QueuePop();
                tmag_transmitted_count++;
                tmag_error = 0U;
            }
            else
            {
                tmag_uart_error_count++;
                tmag_error = 3U;
            }
        }
        else if (measurement_finishing != 0U)
        {
            TMAG_SendFinalStats();
        }
    }
  /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  *
  * Input: MSI = 4 MHz
  * PLLM = 1   ->  4 MHz / 1 = 4 MHz
  * PLLN = 40  ->  4 MHz * 40 = 160 MHz (VCO output)
  * PLLR = 2   ->  160 MHz / 2 = 80 MHz (SYSCLK)
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6; // 4 MHz
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2; // Output 80 MHz to SYSCLK

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  * At 80 MHz, Flash access requires 4 Wait States (FLASH_LATENCY_4).
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; // Switch SYSCLK to PLL
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;       // HCLK = 80 MHz
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;        // PCLK1 = 80 MHz
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;        // PCLK2 = 80 MHz

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}
/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 3999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 499;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, TMAG_CS_Pin|REDE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : TMAG_ALERT_Pin */
  GPIO_InitStruct.Pin = TMAG_ALERT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(TMAG_ALERT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TMAG_CS_Pin REDE_Pin */
  GPIO_InitStruct.Pin = TMAG_CS_Pin|REDE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == TMAG_ALERT_Pin) && (measurement_active != 0U))
    {
        if (tmag_pending_alerts < 0xFFFFFFFFU)
        {
            tmag_pending_alerts++;
        }

        if (tmag_alert_count < 0xFFFFFFFFU)
        {
            tmag_alert_count++;
        }
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
