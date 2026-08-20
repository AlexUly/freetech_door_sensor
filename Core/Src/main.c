/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "modbus_slave.h"
#include "m24c64.h"
#include "stdbool.h"
#include  <time.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

osThreadId defaultTaskHandle;
osThreadId myTask02Handle;
/* USER CODE BEGIN PV */
const int UART_Speeds[] = {12, 24, 48, 96, 192, 384, 1152};
const int UART_Eveness[] = {0, 1, 2};
const int UART_StopBits[] = {1, 2};


extern uint8_t data_length1;
extern uint8_t data_length2;
extern uint8_t uart_receive[BUF_SIZE];
extern MODBUS_SLAVE_TYPE modbus_charger;
extern uint8_t SLAVE_ID_MPU;


volatile time_t global_time;
volatile uint8_t current1 = 0;
volatile uint8_t current2 = 0;
volatile uint32_t event_cur = 0;
volatile uint32_t event_cur_2 = 0;
volatile uint32_t buff_read = 0;
volatile uint8_t last_state_sens1 = 0;
volatile uint8_t last_state_sens2 = 0;
volatile uint16_t event_counter_sensor_1 = 0;
volatile uint16_t event_counter_sensor_2 = 0;

uint32_t speed = 38400;
uint32_t parity = UART_PARITY_NONE;
uint32_t stop_bits = UART_STOPBITS_1;
uint32_t inversion_sens_1 = 0;
uint32_t word_length = UART_WORDLENGTH_8B;
uint32_t inversion_sens_2 = 0;
uint32_t address = 1;
uint32_t UART_SPD = 38400;
uint32_t uptime_sec = 0;
uint32_t start_time = 0;
uint32_t status_mpu = 0;

typedef struct {
    uint8_t page;
    uint8_t offset;
} PageOffset_t;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */




PageOffset_t get_event_location(uint16_t event_index)
{
    PageOffset_t result;
    uint32_t byte_address = event_index * BYTES_PER_EVENT;

    result.page   = byte_address / EEPROM_PAGE_SIZE;
    result.offset = byte_address % EEPROM_PAGE_SIZE;

    return result;
}

uint8_t write_event(uint16_t event_index, uint8_t *data)
{
    PageOffset_t loc = get_event_location(event_index);

    eeprom_write_data(
        &hi2c1,
        loc.page,
        loc.offset,
        data,
		BYTES_PER_EVENT
    );
    return 0;
}

uint8_t read_event(uint16_t event_index, uint8_t *buffer)
{
    PageOffset_t loc = get_event_location(event_index);

    if (loc.offset + BYTES_PER_EVENT > EEPROM_PAGE_SIZE)
    {
        uint8_t first_part = EEPROM_PAGE_SIZE - loc.offset;
        uint8_t second_part = BYTES_PER_EVENT - first_part;

        eeprom_read_data(&hi2c1, loc.page, loc.offset, buffer, first_part);

        eeprom_read_data(&hi2c1, loc.page + 1, 0, buffer + first_part, second_part);

        return 0;
    }

    eeprom_read_data(&hi2c1, loc.page, loc.offset, buffer, BYTES_PER_EVENT);
    return 0;
}
#define REGISTERS_PER_EVENT (BYTES_PER_EVENT / BYTES_PER_REGISTER)

uint8_t read_event_u16(uint16_t reg_index, uint8_t *buffer)
{
    uint32_t byte_addr = reg_index * BYTES_PER_REGISTER;

    uint8_t page = byte_addr / EEPROM_PAGE_SIZE;
    uint8_t offset = byte_addr % EEPROM_PAGE_SIZE;

    eeprom_read_data(&hi2c1, page, offset, buffer, BYTES_PER_REGISTER);

    return 0;
}

static uint32_t get_param_address(uint8_t param_index)
{
    return (PARAM_START_PAGE * EEPROM_PAGE_SIZE) + (param_index * BYTES_PER_PARAM);
}

/**
 * @brief Прочитать 32-битный параметр
 * @param param_index Номер параметра (0..15)
 * @param value Указатель для сохранения значения
 * @return true если успешно
 */
bool read_param(uint8_t param_index, uint32_t *value)
{
//    if (param_index >= PARAM_COUNT) {
//        return false;
//    }

    uint8_t data[4];
    uint32_t addr = get_param_address(param_index);
    uint8_t page = addr / EEPROM_PAGE_SIZE;
    uint8_t offset = addr % EEPROM_PAGE_SIZE;

    eeprom_read_data(&hi2c1, page, offset, data, BYTES_PER_PARAM);
    *value = (data[0] << 24) | (data[1] << 16) |
             (data[2] << 8) | data[3];

    return true;
}

/**
 * @brief Записать 32-битный параметр
 * @param param_index Номер параметра (0..15)
 * @param value Значение для записи
 * @return true если успешно
 */
bool write_param(uint8_t param_index, uint32_t value)
{
    if (param_index >= PARAM_COUNT) {
        return 0;
    }

    uint8_t data[4];
    uint32_t addr = get_param_address(param_index);
    uint8_t page = addr / EEPROM_PAGE_SIZE;
    uint8_t offset = addr % EEPROM_PAGE_SIZE;

    data[0] = (value >> 24) & 0xFF;
    data[1] = (value >> 16) & 0xFF;
    data[2] = (value >> 8) & 0xFF;
    data[3] = value & 0xFF;

    eeprom_write_data(&hi2c1, page, offset, data, BYTES_PER_PARAM);

    HAL_Delay(5);
    return 1;
}

uint8_t write_event_uint32(uint16_t event_index, uint32_t value)
{
    uint8_t data[4];

    data[3] = (value >> 24) & 0xFF;
    data[2] = (value >> 16) & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    data[0] = value & 0xFF;

    return write_event(event_index, data);
}

uint32_t read_event_uint32(uint16_t event_index)
{
    uint8_t data[4];
    uint32_t value = 0;

    if (read_event(event_index, data) == 0) {

        value = (data[0] << 24) | (data[1] << 16) |
                (data[2] << 8) | data[3];
    }

    return value;
}

void set_bit0_state(uint32_t *value, int state)
{
	   if (state) {
	        *value |= (1 << 31);
	    } else {
	        *value &= ~(1 << 31);
	    }
}

bool is_value_in_array(const int arr[], size_t size, int value)
{
    for (size_t i = 0; i < size; i++) {
        if (arr[i] == value) {
            return true;
        }
    }
    return false;
}

void Reinit_USART1(uint32_t new_baudrate)
{
	 HAL_UART_DeInit(&huart1);

	    __HAL_RCC_USART1_FORCE_RESET();
	    __HAL_RCC_USART1_RELEASE_RESET();

	    __HAL_RCC_USART1_CLK_ENABLE();

	    huart1.Init.BaudRate = new_baudrate;

	    if (HAL_UART_Init(&huart1) != HAL_OK) {
	        Error_Handler();
	    }

    if (HAL_RS485Ex_Init(&huart1, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

static void UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
	huart1.Instance = USART1;
	huart1.Init.BaudRate = speed;
	huart1.Init.WordLength = word_length;
	huart1.Init.StopBits = stop_bits;
	huart1.Init.Parity = parity;
	huart1.Init.Mode = UART_MODE_TX_RX;
	huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart1.Init.OverSampling = UART_OVERSAMPLING_16;
	huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT;
	huart1.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
	if (HAL_RS485Ex_Init(&huart1, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
	{
	Error_Handler();
	}
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  MX_DMA_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */


  status_mpu = UNSYNCH;
   read_param(PARAM_UART_SPEED, &speed);

   if(is_value_in_array(UART_Speeds, 7, speed)){
	   speed = speed * 100;
    }
   volatile int a = UART_PARITY_ODD;

   read_param(PARAM_UART_PARITY, &parity);

   if(is_value_in_array(UART_Eveness,3, parity)){
    	  if(parity == 0){
    		  parity = UART_PARITY_NONE;
    		  word_length = UART_WORDLENGTH_8B;
    	  }
    	  else if(parity == 1){
    		  parity = UART_PARITY_ODD;
    		  word_length = UART_WORDLENGTH_9B;
    	  }
    	  else if(parity == 2){
    	     parity = UART_PARITY_EVEN;
    	     word_length = UART_WORDLENGTH_9B;
    	  }
     }

   read_param(PARAM_UART_STOP_BITS, &stop_bits);


   if(is_value_in_array(UART_StopBits,2, stop_bits)){
    	  if(stop_bits == 1){
    		  stop_bits = UART_STOPBITS_1;
    	  }
    	  else if(stop_bits == 2){
    		  stop_bits = UART_STOPBITS_2;
          }

     }
   read_param(PARAM_SENSOR_INVERSION_SENS_1, &inversion_sens_1);
   read_param(PARAM_SENSOR_INVERSION_SENS_2, &inversion_sens_2);
   read_param(PARAM_MODBUSS_ADDRESS, &address);
   SLAVE_ID_MPU = address;
   read_param(PARAM_TIME_OFFSET, &start_time);

   UART_Init();
   USART1->CR3 |= USART_CR3_OVRDIS;
   SYSCFG->CFGR1 |= SYSCFG_CFGR1_USART1RX_DMA_RMP;

   __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
   // Now start DMA with idle detection
   HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_IT(&huart1, uart_receive, BUF_SIZE);
   //HAL_UART_Receive_IT(&huart1, uart_receive, BUF_SIZE);

  //MX_USART1_UART_Init();
 //HAL_UART_Receive_IT(&huart1, uart_receive, BUF_SIZE);

  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  uint8_t tx_data[4];

	current1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
	current2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
	last_state_sens1 = current1;
	last_state_sens2 = current2;
	mpu_reg.HoldingRegisters[5] = speed;
	mpu_reg.HoldingRegisters[6] = parity;
	mpu_reg.HoldingRegisters[7] = stop_bits;
	mpu_reg.HoldingRegisters[8] = inversion_sens_1;
	mpu_reg.HoldingRegisters[9] = address;
	mpu_reg.HoldingRegisters[12] = inversion_sens_2;
	mpu_reg.HoldingRegisters[15] = status_mpu;
//  if(is_value_in_array(UART_Speeds,7 , speed)){
//	  UART_SPD = speed * 100;
//	  Reinit_USART1(UART_SPD);
//	  status = HAL_UARTEx_ReceiveToIdle_IT(&huart1, uart_receive, BUF_SIZE);
//  }
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 96);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of myTask02 */
  osThreadDef(myTask02, StartTask02, osPriorityIdle, 0, 96);
  myTask02Handle = osThreadCreate(osThread(myTask02), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, RESET);

  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  huart1.Init.BaudRate = 38400;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT;
  huart1.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
  if (HAL_RS485Ex_Init(&huart1, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : PF0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1) {
        // Process your data...
        memcpy(modbus_charger.slaveRxBuf, uart_receive, Size);
        MODBUS_SetSlaveStatus(MB_SLAVE_WAIT_HANDLE);
        modbus_charger.receiveCounter = Size;
        // Restart IT reception for the next byte
        HAL_UARTEx_ReceiveToIdle_IT(huart, uart_receive, BUF_SIZE);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        if (huart->ErrorCode == HAL_UART_ERROR_ORE)
        {
        	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
               huart->ErrorCode = HAL_UART_ERROR_NONE;
        }
        if(huart->ErrorCode == 4){
        	huart->ErrorCode = HAL_UART_ERROR_NONE;
        }
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */

/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	 if(MODBUS_GetSlaveStatus() == MB_SLAVE_WAIT_HANDLE)
	{
		MODBUS_SlaveHandler();
		MODBUS_SetSlaveStatus(MB_SLAVE_IDLE);
	}
	 volatile uint16_t remaining = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
	uptime_sec = start_time + xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
	mpu_reg.HoldingRegisters[0] = uptime_sec;
	mpu_reg.HoldingRegisters[0] = uptime_sec >> 8;
	mpu_reg.HoldingRegisters[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
	mpu_reg.HoldingRegisters[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
	mpu_reg.HoldingRegisters[15] = event_counter_sensor_1;
	mpu_reg.HoldingRegisters[16] = event_counter_sensor_2;
	global_time = (time_t)uptime_sec;
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/


/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
  /* Infinite loop */
  for(;;)
  {
	  current1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
	  volatile uint32_t buff = 0;
	  volatile uint32_t signed_uptime = uptime_sec;
	  int flag = 1;
	  if (current1 == RESET && last_state_sens1 == SET) {
		   last_state_sens1 = RESET;
		   volatile uint8_t value = RESET;
		   if(inversion_sens_1)
			   value = !value;
		   set_bit0_state(&signed_uptime, value);
		   write_event_uint32(event_counter_sensor_1, signed_uptime);
		   event_cur = event_counter_sensor_1;
		   event_counter_sensor_1 = (event_counter_sensor_1 + 1) % 200;
		   buff = read_event_uint32(event_cur);
	  }
	  else if (current1 == SET && last_state_sens1 == RESET) {
		   last_state_sens1 = SET;
		   uint8_t value = SET;
		   if(inversion_sens_1)
			   value = !value;
		   set_bit0_state(&signed_uptime, 0);
		   write_event_uint32(event_counter_sensor_1, signed_uptime);
		   event_cur = event_counter_sensor_1;
		   event_counter_sensor_1 = (event_counter_sensor_1 + 1) % 200;
	  }
	  current2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);

	  if (current2 == RESET && last_state_sens1 == SET) {
		   last_state_sens2 = RESET;
		   uint8_t value = RESET;
		   if(inversion_sens_2)
			   value = !value;
		   set_bit0_state(&signed_uptime, 0);
		   write_event_uint32(event_counter_sensor_2 + 200, signed_uptime);
		   event_cur_2 = event_counter_sensor_2;
		   event_counter_sensor_2 = (event_counter_sensor_2 + 1) % 200;

	  }
	  else if (current2 == SET && last_state_sens2 == RESET) {
		   last_state_sens2 = SET;
		   uint8_t value = SET;
		   if(inversion_sens_2)
			   value = !value;
		   set_bit0_state(&signed_uptime, 0);
		   write_event_uint32(event_counter_sensor_2 + 200, signed_uptime);
		   event_cur_2 = event_counter_sensor_2;
		   event_counter_sensor_2 = (event_counter_sensor_2 + 1) % 200;
	  }
    osDelay(200);
  }
  /* USER CODE END StartTask02 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
