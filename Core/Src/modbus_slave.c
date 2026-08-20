#include "main.h"
#include <string.h>
#include "modbus_slave.h"
#include "crc.h"

#define INPUT_REGISTERS_SIZE 100
#define HOLDING_REGISTERS_SIZE 0xDE

extern I2C_HandleTypeDef hi2c1;

uint8_t modbus_transmit[200] = {0};


uint16_t start_adr;
uint8_t data_length1 = 0;
uint8_t data_length2 = 0;
uint8_t data_length = 0;
uint8_t uart_receive[BUF_SIZE];

static uint32_t evseBootloaderSoftStart = 1;

extern UART_HandleTypeDef huart1;
extern uint32_t speed;
extern uint32_t parity;
extern uint32_t stop_bits;
extern uint32_t inversion_sens_1;
extern uint32_t inversion_sens_2;
extern uint32_t address;
extern uint32_t start_time;

MODBUS_SLAVE_TYPE modbus_charger;
uint8_t SLAVE_ID_MPU = 4;
uint16_t REG_COMMAND_TIMEOUT_WAIT = 30;
uint16_t *CCMRAM = (uint16_t *)CCMRAM_START_ADDR;


volatile MPU_REG mpu_reg;

#define MODBUS_EXCEPTION_ILLEGAL_FUNCTION                           (0x01U)
#define MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS                       (0x02U)
#define MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE                         (0x03U)
#define MODBUS_EXCEPTION_SLAVE_DEVICE_FAILURE                       (0x04U)
#define MODBUS_EXCEPTION_ACKNOWLEDGE                                (0x05U)
#define MODBUS_EXCEPTION_SLAVE_DEVICE_BUSY                          (0x06U)
#define MODBUS_EXCEPTION_MEMORY_PARITY_ERROR                        (0x08U)
#define MODBUS_EXCEPTION_GATEWAY_PATH_UNAVAILABLE                   (0x0AU)
#define MODBUS_EXCEPTION_GATEWAY_TARGET_DEVICE_FAILED_TO_RESPOND    (0x0BU)
#define MODBUS_EXCEPTION_ERROR_READ_FILE							(0x0CU)

//modbus packet structure
#define MODBUS_DEVICE_ADDRESS_IDX       (0U)
#define MODBUS_FUNCTION_CODE            (1U)

//modbus error responce structure
#define MODBUS_ERROR_CODE               (2U)
#define MODBUS_ERROR_CRC_LO             (3U)
#define MODBUS_ERROR_CRC_HI             (4U)
#define IBP_SETTINGS_REGS_QUANTITY		(28U)
#define IBP_QNT             (0U)

//#define TIM_MODBUS_SLAVE				TIM11


uint16_t REG_ON_COMMAND_TIME_DELAY_HOLD = 10;


static uint8_t MODBUS_ReadInputReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf);
static uint8_t MODBUS_ReadHoldingReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf);
static uint8_t MODBUS_WriteSingleReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf);
static uint8_t MODBUS_WriteMultipleReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf);
void MODBUS_ErrorMessage(uint8_t slave_ID, uint8_t fuction_ID, uint8_t error_ID, uint8_t *ptr_tx_buf, uint8_t *ptr_len);
void MODBUS_SlaveStartTransmit(void);
void fill_input_regs();
void fill_holding_regs();

//**************************************************************************************************
// @Function      MODBUS_ErrorMessage()
//--------------------------------------------------------------------------------------------------
// @Description   Set modbus status variable
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   None
//--------------------------------------------------------------------------------------------------
// @Parameters    status
//**************************************************************************************************

void MODBUS_ErrorMessage(uint8_t slave_ID, uint8_t fuction_ID, uint8_t error_ID, uint8_t *ptr_tx_buf, uint8_t *ptr_len)
{

	uint8_t  i                         = 0;
	uint16_t packetCrc                 = 0;

	for(i=0; i < vMAX_PACK_bSIZE; i++)
	{
		ptr_tx_buf[i] = 0;
	}

	ptr_tx_buf[MODBUS_DEVICE_ADDRESS_IDX] = slave_ID;
	ptr_tx_buf[MODBUS_FUNCTION_CODE]      = fuction_ID | (1<<7U);
	ptr_tx_buf[MODBUS_ERROR_CODE]         = error_ID;

	packetCrc = CRC_GetCrc16(ptr_tx_buf, 3U);

	ptr_tx_buf[MODBUS_ERROR_CRC_LO]       = (uint8_t)(packetCrc);
	ptr_tx_buf[MODBUS_ERROR_CRC_HI]       = (uint8_t)(packetCrc >> 8);
	*ptr_len = 5;

}


void Response_Preset_Multiple_Registers(UART_HandleTypeDef *huart, uint8_t address, uint16_t adr, uint8_t size)
{
	if(size > 100)
		return;
	memset(modbus_transmit, 0, 8);
	modbus_transmit[0] = address;
	modbus_transmit[1] = CMD_MB_WRITE_PRESET_MULTIPLE_REGISTERS;
	modbus_transmit[2] = size >> 8;
	modbus_transmit[3] = size;
	modbus_transmit[4] = adr >> 8;
	modbus_transmit[5] = adr;

	uint16_t crc_calc;
	crc_calc = Get_CRC(modbus_transmit, 6);

	modbus_transmit[6] = crc_calc;
	modbus_transmit[7] = crc_calc >> 8;

	HAL_UART_Transmit_DMA(huart, modbus_transmit, 8);
}
void Response_Input_Registers(UART_HandleTypeDef *huart, uint8_t address, uint16_t *mas, uint8_t size)
{
	if(size > 100)
		return;
	memset(modbus_transmit, 0, 200);
	modbus_transmit[0] = address;
	modbus_transmit[1] = CMD_MB_READ_INPUT_REGISTERS;
	modbus_transmit[2] = size;
	uint8_t k = 0;
	for(int i = 0; i < size; i += 2)
	{
		modbus_transmit[3 + i]     = mas[k] >> 8;
		modbus_transmit[3 + i + 1] = mas[k] & 0xFF;
		k++;
	}

	uint16_t crc_calc;
	crc_calc = Get_CRC(modbus_transmit, 3+size);

	modbus_transmit[3+size] = crc_calc;
	modbus_transmit[4+size] = crc_calc >> 8;
	if (huart->Instance == USART1) {
		//RS485_ON;
	}
	HAL_UART_Transmit_DMA(huart, modbus_transmit, 3+size+2);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1) {
		//RS485_OFF;
	}

}



//static void MODBUS_ErrorMessage(uint8_t slave_ID, uint8_t fuction_ID, uint8_t error_ID, uint8_t *ptr_tx_buf, uint8_t *ptr_len)
//{
//	uint16_t packetCrc = 0;
//
//	ptr_tx_buf[MODBUS_DEVICE_ADDRESS_IDX] = slave_ID;
//	ptr_tx_buf[MODBUS_FUNCTION_CODE] = fuction_ID | (1 << 7U);
//	ptr_tx_buf[MODBUS_ERROR_CODE] = error_ID;
//
//	packetCrc = Get_CRC(ptr_tx_buf, 3U);
//
//	ptr_tx_buf[MODBUS_ERROR_CRC_LO] = (uint8_t) (packetCrc);
//	ptr_tx_buf[MODBUS_ERROR_CRC_HI] = (uint8_t) (packetCrc >> 8);
//	*ptr_len = 5;
//
//}

//**************************************************************************************************
// @Function      MODBUS_ReadHoldingReg()
//--------------------------------------------------------------------------------------------------
// @Description   Read modbus holding register
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   None
//-------

//**************************************************************************************************
// @Function      MODBUS_GetMasterStatus()
//--------------------------------------------------------------------------------------------------
// @Description   Get modbus status variable
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   Status
//--------------------------------------------------------------------------------------------------
// @Parameters    None
//**************************************************************************************************

MODBUS_SLAVE_STATUS MODBUS_GetSlaveStatus(void)
{
	return modbus_charger.slaveStatus;
}


void MODBUS_SetSlaveStatus(MODBUS_SLAVE_STATUS status)
{
	modbus_charger.slaveStatus = status;
}



//**************************************************************************************************
// @Function      MODBUS_masterStartTransmit()
//--------------------------------------------------------------------------------------------------
// @Description   Launch the modbus master packet
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   None
//--------------------------------------------------------------------------------------------------
// @Parameters    None
//**************************************************************************************************

//uint8_t transmit_checker = 0;


void MODBUS_SlaveStartTransmit(void)
{
	//delay for space between frames
//	osDelay(2);
	//HAL_GPIO_WritePin(USART1_DIR_GPIO_Port, USART1_DIR_Pin, ENABLE);
	modbus_charger.receiveCounter = 0;
	modbus_charger.transmitCounter = 0;
//	__HAL_UART_DISABLE_IT(&huart_ras_pi, UART_IT_RXNE);
//	USART2->DR = (modbus_charger.slaveTxBuf[modbus_charger.transmitCounter] & (uint16_t)0x01FF);
//	__HAL_UART_ENABLE_IT(&huart_ras_pi, UART_IT_TC);
//	modbus_charger.transmitCounter++;
	UART_HandleTypeDef *huart;
	huart = &huart1;
	uint8_t temp_buf[256];
	//transmit_checker++;
	if (modbus_charger.transmitCounter < modbus_charger.transmitQuantity){

		int i;
		for(i = 0;modbus_charger.transmitCounter < modbus_charger.transmitQuantity;modbus_charger.transmitCounter++){
			temp_buf[i] = (modbus_charger.slaveTxBuf[modbus_charger.transmitCounter] & (uint16_t)0x01FF);
			i++;
		}
		HAL_UART_Transmit_IT(huart, temp_buf, i);
	}
}





static uint8_t MODBUS_ReadHoldingReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf)
{
	volatile uint16_t inputQuantity             = 0;
	volatile int32_t  startADDRinput = 0, ADDR  = 0;
	volatile uint16_t packetCrc                 = 0;
	volatile uint8_t  i                         = 0;
	volatile uint16_t *ptr_TX                   = 0;
	volatile uint8_t  slave_ID                  = 0;


	slave_ID       = ptr_rx_buf[0];
	startADDRinput = (uint16_t) (ptr_rx_buf[2]<<8) + ptr_rx_buf[3];
	inputQuantity  = (uint16_t) (ptr_rx_buf[4]<<8) + ptr_rx_buf[5];

	for(i=0; i < vMAX_PACK_bSIZE; i++)
	{
		ptr_tx_buf[i] = 0;
	}


#if _PROTOCOL_TYPE == 1

	if((startADDRinput >= HOLDING_REG_START) && (startADDRinput <= HOLDING_REG_LAST))
	{
		ADDR = startADDRinput - HOLDING_REG_START;
		if(ADDR < 0) return 1;

		if((ADDR + inputQuantity) > HOLDING_REG_QUANTITY) return 1;

		ptr_TX = &mpu_reg.HoldingRegisters[0];

		for(i = 0; i < inputQuantity; i++)
		{
			ptr_tx_buf[3 + i*2]     = ptr_TX[ADDR + i] >> 8;
			ptr_tx_buf[3 + i*2 + 1] = ptr_TX[ADDR + i] & 0xFF;
		}
	}
	else
	{
		return 1;
	}
#else
		if(startADDRinput < HOLDING_REG_QUANTITY)
		{
			ADDR = startADDRinput;
		}
		else if((startADDRinput >= HOLDING_REG_START) && (startADDRinput < HOLDING_REG_LAST))
		{
			ADDR = startADDRinput - HOLDING_REG_START;
		}
		else if ((startADDRinput >= HOLDING_REG_START_BOOTLOADER) && (startADDRinput < HOLDING_REG_LAST_BOOTLOADER))
		{
			ADDR = startADDRinput;
		}
		else
		{
			return 1;
		}

		if((ADDR >= 0U) && (ADDR < HOLDING_REG_QUANTITY))
		{
			if((ADDR + inputQuantity) > HOLDING_REG_QUANTITY)
				return 1;

			ptr_TX = (uint16_t *)mpu_reg.HoldingRegisters;
			//=========================================================================================

			//=========================================================================================
  			for(i = 0; i < inputQuantity; i++)
  			{

				for(i = 0; i < inputQuantity; i++)
				{
					if((ADDR + i) >= 0 && (ADDR + i) <= 800){
						volatile uint8_t tx_data[2];
						read_event_u16(ADDR + i, tx_data);
						ptr_tx_buf[3 + i*2]     = tx_data[1];
						ptr_tx_buf[3 + i*2 + 1] = tx_data[0];
					}
					else{
						volatile uint16_t temp0;
						ptr_tx_buf[3 + i*2]     = ptr_TX[800 - ADDR + i] >> 8;
						ptr_tx_buf[3 + i*2 + 1] = ptr_TX[800 - ADDR + i] & 0xFF;
						temp0 = ptr_TX[800 - ADDR + i] >> 8;
						temp0 = ptr_TX[800 - ADDR + i] & 0xFF;
					}
				}


  			}
  		}
		else if ((ADDR >= HOLDING_REG_START_BOOTLOADER) && (ADDR < HOLDING_REG_LAST_BOOTLOADER))
		{
			if((ADDR + inputQuantity) > (HOLDING_REG_QUANTITY_BOOTLOADER + HOLDING_REG_START_BOOTLOADER))
			{
				return 1;
			}
			ADDR -= HOLDING_REG_START_BOOTLOADER;

			ptr_TX = CCMRAM;

			for(i = 0; i < inputQuantity; i++)
			{
				ptr_tx_buf[3 + i*2]     = ptr_TX[ADDR + i] >> 8;
				ptr_tx_buf[3 + i*2 + 1] = ptr_TX[ADDR + i] & 0xFF;
			}
		}
		else
		{
			return 1;
		}
#endif


	ptr_tx_buf[MODBUS_DEVICE_ADDRESS_IDX] = slave_ID;
	ptr_tx_buf[MODBUS_FUNCTION_CODE]      = MODBUS_COMMAND_READ_HOLDING_REGISTERS;
	ptr_tx_buf[2] = inputQuantity * 2U;

	packetCrc = CRC_GetCrc16(ptr_tx_buf, (3 + inputQuantity * 2U));

	ptr_tx_buf[inputQuantity * 2U + 3] = (uint8_t)(packetCrc);
	ptr_tx_buf[inputQuantity * 2U + 4] = (uint8_t)(packetCrc >> 8);
	*ptr_len = inputQuantity * 2U + 5;
	return 0;
}

//**************************************************************************************************
// @Function      MODBUS_ReadInputReg()
//--------------------------------------------------------------------------------------------------
// @Description   Set modbus status variable
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   None
//--------------------------------------------------------------------------------------------------
// @Parameters    status
//**************************************************************************************************

static uint8_t MODBUS_ReadInputReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf)
{
	uint16_t inputQuantity             = 0;
	int32_t  startADDRinput = 0, ADDR  = 0;
	uint16_t packetCrc                 = 0;
	uint8_t  i                         = 0;
	volatile uint16_t *ptr_TX          = 0;
	uint8_t  slave_ID                  = 0;

	slave_ID       = ptr_rx_buf[0];
	startADDRinput = (uint16_t) (ptr_rx_buf[2]<<8) + ptr_rx_buf[3];
	inputQuantity  = (uint16_t) (ptr_rx_buf[4]<<8) + ptr_rx_buf[5];

	for(i=0; i < vMAX_PACK_bSIZE; i++)
	{
		ptr_tx_buf[i] = 0;
	}

#if _PROTOCOL_TYPE == 1
	if((startADDRinput >= INPUT_REG_START) && (startADDRinput <= INPUT_REG_LAST))
	{
		ADDR = startADDRinput - INPUT_REG_START;HAL_UART_RxCpltCallback
		if(ADDR < 0) return 1;

		if((ADDR + inputQuantity) > INPUT_REG_QUANTITY) return 1;

		ptr_TX = mpu_reg.InputRegisters;

		for(i = 0; i < inputQuantity; i++)
		{
			ptr_tx_buf[3 + i*2]     = ptr_TX[ADDR + i] >> 8;
			ptr_tx_buf[3 + i*2 + 1] = ptr_TX[ADDR + i] & 0xFF;
		}

	}
	else
	{
		return 1;
	}
#else
	if(startADDRinput < INPUT_REG_QUANTITY)
	{
		ADDR = startADDRinput;
	}
	else if((startADDRinput >= INPUT_REG_START) && (startADDRinput < INPUT_REG_LAST))
	{
		ADDR = startADDRinput - INPUT_REG_START;
	}
	else
	{
		return 1;
	}

	if((ADDR >= 0U) && (ADDR < INPUT_REG_QUANTITY))
	{

		if((ADDR + inputQuantity) > INPUT_REG_QUANTITY) return 1;

		ptr_TX = (uint16_t *)mpu_reg.InputRegisters;

		for(i = 0; i < inputQuantity; i++)
		{
			ptr_tx_buf[3 + i*2]     = ptr_TX[ADDR + i] >> 8;
			ptr_tx_buf[3 + i*2 + 1] = ptr_TX[ADDR + i] & 0xFF;
		}
	}
	else
	{
		return 1;
	}
#endif
	ptr_tx_buf[MODBUS_DEVICE_ADDRESS_IDX] = slave_ID;
	ptr_tx_buf[MODBUS_FUNCTION_CODE]      = MODBUS_COMMAND_READ_INPUT_REGISTERS;
	ptr_tx_buf[2] = inputQuantity * 2U;

	packetCrc = CRC_GetCrc16(ptr_tx_buf, (3 + inputQuantity * 2U));

	ptr_tx_buf[inputQuantity * 2U + 3] = (uint8_t)(packetCrc);
	ptr_tx_buf[inputQuantity * 2U + 4] = (uint8_t)(packetCrc >> 8);
	*ptr_len = inputQuantity * 2U + 5;

	return 0;
}



uint8_t MODBUS_WriteMultipleReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf)
{
	uint16_t regQuantity = 0;
	int32_t startADDRinput = 0, ADDR = 0;
	uint8_t i = 0;
	uint8_t slave_ID = 0;
	int8_t id = 0;

	slave_ID = ptr_rx_buf[0];

	if(slave_ID != SLAVE_ID_MPU)
		return 1;

	id = slave_ID - 1U;
	if(id < 0)
		return 1;

	startADDRinput = (uint16_t) (ptr_rx_buf[2] << 8) + ptr_rx_buf[3];
	regQuantity = (uint16_t) (ptr_rx_buf[4] << 8) + ptr_rx_buf[5];

	if(startADDRinput < 1000U)
	{
		ADDR = startADDRinput;
	}
	else if((startADDRinput >= HOLDING_REG_START) && (startADDRinput < HOLDING_REG_LAST))
	{
		ADDR = startADDRinput - HOLDING_REG_START;
	}
	else
	{
		return 1;
	}

	if((ADDR >= 0) && (ADDR <= HOLDING_REG_QUANTITY))
	{
		if((ADDR + regQuantity) > HOLDING_REG_QUANTITY)
		{
			return 1;
		}

		for (i = 0; i < regQuantity; i++)
		{
			uint16_t data = (uint16_t) (ptr_rx_buf[7 + i * 2] << 8) + ptr_rx_buf[8 + i * 2];
			mpu_reg.HoldingRegisters[ADDR + i] = data;
		}
	}

	else
	{
		return 1;
	}

//	MODBUS_ErrorMessage(slave_ID, CMD_MB_WRITE_PRESET_MULTIPLE_REGISTERS, MODBUS_EXCEPTION_ACKNOWLEDGE, ptr_tx_buf, ptr_len);
	return 0;
}


//**************************************************************************************************
// @Function      MODBUS_WriteSingleReg()
//--------------------------------------------------------------------------------------------------
// @Description   Write modbus single register
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   None
//--------------------------------------------------------------------------------------------------
// @Parameters    status
//**************************************************************************************************

static uint8_t MODBUS_WriteSingleReg(uint8_t *ptr_tx_buf, uint8_t *ptr_len, uint8_t *ptr_rx_buf)
{
	volatile uint8_t  slave_ID       = 0;
	volatile uint16_t inputQuantity  = 0;
	volatile int32_t  startADDRinput = 0, ADDR  = 0;
	volatile uint16_t *ptr_TX        = 0;
	volatile uint16_t value 			= 0;

	slave_ID       = ptr_rx_buf[0];
	startADDRinput = (uint16_t) (ptr_rx_buf[2]<<8) + ptr_rx_buf[3];

	for(uint8_t i=0; i < vMAX_PACK_bSIZE; i++)
	{
		ptr_tx_buf[i] = 0;
	}

#if _PROTOCOL_TYPE == 1
	if((startADDRinput >= HOLDING_REG_START) && (startADDRinput <= HOLDING_REG_LAST))
	{
		ADDR = startADDRinput - HOLDING_REG_START;
		if(ADDR < 0)
		{

			return 1;
		}

		ptr_TX = mpu_reg.HoldingRegisters;

		ptr_TX[ADDR]     = (ptr_rx_buf[4] << 8) | ptr_rx_buf[5];
	}
	else
	{
		return 1;
	}
#else
	if(startADDRinput < HOLDING_REG_QUANTITY)
	{
		ADDR = startADDRinput;
	}
	else if((startADDRinput >= HOLDING_REG_START) && (startADDRinput < HOLDING_REG_LAST))
	{
		ADDR = startADDRinput - HOLDING_REG_START;
	}
	else if ((startADDRinput >= HOLDING_REG_START_BOOTLOADER) && (startADDRinput < HOLDING_REG_LAST_BOOTLOADER))
	{
		ADDR = startADDRinput;
	}
	else
	{
		return 1;
	}

	if((ADDR >= 0U) && (ADDR < HOLDING_REG_QUANTITY))
	{
		ptr_TX = (uint16_t *)mpu_reg.HoldingRegisters;

		ptr_TX[ADDR]     = (ptr_rx_buf[4] << 8) | ptr_rx_buf[5];
		if(ADDR == PARAM_UART_SPEED_ADDR){
			if(is_value_in_array(ptr_TX[ADDR], 7, speed)){
				speed = ptr_TX[ADDR];
				write_param(PARAM_UART_SPEED, speed);
			}
			//HAL_NVIC_SystemReset();
		}
		else if(ADDR == PARAM_MODBUSS_ADDRESS_ADDR){
			if(ptr_TX[ADDR] >= 1 && ptr_TX[ADDR] <= 255){
				SLAVE_ID_MPU = ptr_TX[ADDR];
				write_param(PARAM_MODBUSS_ADDRESS, SLAVE_ID_MPU);
			}
			}
		else if(ADDR == PARAM_UART_PARITY_ADDR){
			if(ptr_TX[ADDR] >= 0 && ptr_TX[ADDR] <= 2){
				parity = ptr_TX[ADDR];
				write_param(PARAM_UART_PARITY, parity);
			}
		}
		else if(ADDR == PARAM_UART_STOP_BITS_ADDR){
			if(ptr_TX[ADDR] >= 1 && ptr_TX[ADDR] <= 2){
				stop_bits = ptr_TX[ADDR];
				write_param(PARAM_UART_STOP_BITS, stop_bits);
			}
		}
		else if(ADDR == PARAM_SENSOR_INVERSION_SENSOR1_ADDR){
			inversion_sens_1 = ptr_TX[ADDR];
			write_param(PARAM_SENSOR_INVERSION_SENS_1, inversion_sens_1);
		}
		else if(ADDR == PARAM_SENSOR_INVERSION_SENSOR2_ADDR){
			inversion_sens_2 = ptr_TX[ADDR];
			write_param(PARAM_SENSOR_INVERSION_SENS_2, inversion_sens_2);
		}
		else if(ADDR == PARAM_TIME_OFFSET_ADDR){
			start_time = ptr_TX[ADDR];
			mpu_reg.HoldingRegisters[15] = SYNCHED;
			write_param(PARAM_TIME_OFFSET, start_time);
		}
		else if(ADDR == COMMAND_RESET_ADDR){
			if(ptr_TX[ADDR])
				HAL_NVIC_SystemReset();
		}
		else if(ADDR == COMMAND_FACTORY_PARAMS){
			if(ptr_TX[ADDR]){
				write_param(PARAM_UART_SPEED, 38400);
				write_param(PARAM_MODBUSS_ADDRESS, 4);
				write_param(PARAM_UART_PARITY, UART_PARITY_NONE);
				write_param(PARAM_UART_STOP_BITS, UART_STOPBITS_1);
				write_param(PARAM_SENSOR_INVERSION_SENS_1, 0);
				write_param(PARAM_SENSOR_INVERSION_SENS_2, 0);
				write_param(PARAM_TIME_OFFSET, 0);
				HAL_NVIC_SystemReset();
			}
		}
	}
	else if ((ADDR >= HOLDING_REG_START_BOOTLOADER) && (ADDR < HOLDING_REG_LAST_BOOTLOADER))
	{
		if(ADDR > (HOLDING_REG_QUANTITY_BOOTLOADER+HOLDING_REG_START_BOOTLOADER))
		{
			return 1;
		}
		ADDR -= HOLDING_REG_START_BOOTLOADER;

		ptr_TX = CCMRAM;

		ptr_TX[ADDR]     = (ptr_rx_buf[4] << 8) | ptr_rx_buf[5];
	}
	else
	{
		return 1;
	}
#endif
	for(uint8_t i = 0; i < 8U; i++)
	{
		ptr_tx_buf[i] = ptr_rx_buf[i];
	}

	*ptr_len = 8U;

	return 0;
}


//uint32_t mod_rec_checker = 0;
//============================================================================================================================
uint8_t MODBUS_SlaveHandler(void)
{
  if (modbus_charger.receiveCounter <= 5)
  {
    return 0;
  }

  uint16_t packetCrc = CRC_GetCrc16(modbus_charger.slaveRxBuf, (modbus_charger.receiveCounter - 2));

  /* Если контрольная сумма посылки совпадает - продолжаем */
  if ( (modbus_charger.slaveRxBuf[modbus_charger.receiveCounter - 2] == (uint8_t)( packetCrc & 0xFF)) && (modbus_charger.slaveRxBuf[modbus_charger.receiveCounter - 1] == (uint8_t)( packetCrc >> 8)))
    {
	  //mod_rec_checker++;
        uint8_t slave_ID    = 0;
        uint8_t function_ID = 0;
        uint8_t res         = 0;


        SLAVE_ID_MPU = 4;

        slave_ID    = modbus_charger.slaveRxBuf[MODBUS_DEVICE_ADDRESS_IDX];
        function_ID = modbus_charger.slaveRxBuf[MODBUS_FUNCTION_CODE];

        if(slave_ID == SLAVE_ID_MPU)
        {
        switch(function_ID)
        {

          case MODBUS_COMMAND_READ_COILS:
            break;

      case MODBUS_COMMAND_READ_DISCRETE_INPUTS:
          break;

      case MODBUS_COMMAND_READ_HOLDING_REGISTERS:
          res = MODBUS_ReadHoldingReg(modbus_charger.slaveTxBuf, &modbus_charger.transmitQuantity, modbus_charger.slaveRxBuf);
          MODBUS_SlaveStartTransmit(); // introduced

        break;

      case MODBUS_COMMAND_READ_INPUT_REGISTERS:
          res = MODBUS_ReadInputReg(modbus_charger.slaveTxBuf, &modbus_charger.transmitQuantity, modbus_charger.slaveRxBuf);
          MODBUS_SlaveStartTransmit(); // introduced
        break;

      case MODBUS_COMMAND_WRITE_SINGLE_COIL:
        break;

      case MODBUS_COMMAND_WRITE_SINGLE_REGISTER:
          res = MODBUS_WriteSingleReg(modbus_charger.slaveTxBuf, &modbus_charger.transmitQuantity, modbus_charger.slaveRxBuf);
          MODBUS_SlaveStartTransmit(); // introduced

        break;

      case MODBUS_COMMAND_WRITE_MULTIPLE_COILS:
        break;

      case MODBUS_COMMAND_WRITE_MULTIPLE_REGISTERS:


          res = MODBUS_WriteMultipleReg(modbus_charger.slaveTxBuf, &modbus_charger.transmitQuantity, modbus_charger.slaveRxBuf);
          MODBUS_SlaveStartTransmit(); // introduced

        break;

      case MODBUS_COMMAND_READ_FILE_RECORD:
        break;
      case MODBUS_CAN_TRANSIT_GBT:
        break;

      default :
        break;

        }
  }

    if (res == 1U) {
      MODBUS_ErrorMessage(slave_ID, function_ID, MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS, modbus_charger.slaveTxBuf, &modbus_charger.transmitQuantity);
      MODBUS_SlaveStartTransmit();
    }
  }

  modbus_charger.receiveCounter = 0;
  return 0;
}

//============================================================================================================================

void modbus_task_new(){
	if(MODBUS_GetSlaveStatus() == MB_SLAVE_WAIT_HANDLE)
	{
		MODBUS_SlaveHandler();
		MODBUS_SetSlaveStatus(MB_SLAVE_IDLE);
		process_holding_regs();
	}
	osDelay(1);
}


void process_holding_regs(){

}

void init_fill_holding_regs(){
//	/*mpu_reg.HoldingRegisters[0]		= &con_data[0].max_energy;
//	mpu_reg.HoldingRegisters[1]		= &con_data[0].max_charge_time_minutes;
//	mpu_reg.HoldingRegisters[2]		= &con_data[0].bSTART;
//	mpu_reg.HoldingRegisters[3]		= &con_data[0].I_max.i_Reg;
//
//
//	mpu_reg.HoldingRegisters[4]		= &con_data[1].max_energy;
//	mpu_reg.HoldingRegisters[5]		= &con_data[1].max_charge_time_minutes;
//	mpu_reg.HoldingRegisters[6]		= &con_data[1].bSTART;
//	mpu_reg.HoldingRegisters[7]		= &con_data[1].I_max.i_Reg;
//
//	mpu_reg.HoldingRegisters[8]		= &arr_koef_U_LX[0].p1y;
//	mpu_reg.HoldingRegisters[9]		= &arr_koef_U_LX[1].p1y;
//	mpu_reg.HoldingRegisters[10]	= &arr_koef_U_LX[2].p1y;
//
//	mpu_reg.HoldingRegisters[12]	= &arr_koef_U_LX[0].p2y;
//	mpu_reg.HoldingRegisters[13]	= &arr_koef_U_LX[1].p2y;
//	mpu_reg.HoldingRegisters[14]	= &arr_koef_U_LX[2].p2y;
//
//	mpu_reg.HoldingRegisters[20]	= &REG_ON_COMMAND_TIME_DELAY_HOLD;
//	mpu_reg.HoldingRegisters[21]	= &REG_AUTOSTART_MODE;
//	mpu_reg.HoldingRegisters[22]	= &REG_COMMAND_TIMEOUT_WAIT;
//	mpu_reg.HoldingRegisters[22]	= &REG_BUTTONS_ENABLED;
//	mpu_reg.HoldingRegisters[22]	= &REG_LOCKS_ENABLED;
//	mpu_reg.HoldingRegisters[30]	= &con_data[0].timer_impulse_lock;
//	mpu_reg.HoldingRegisters[31]	= &con_data[1].timer_impulse_lock;
//
//    mpu_reg.InputRegistersPtr[0] = &U_LX[0];
//    mpu_reg.InputRegistersPtr[1] = &U_LX[1];
//    mpu_reg.InputRegistersPtr[2] = &U_LX[2];
//    mpu_reg.InputRegistersPtr[3] = &U_LX[3] ;
//    mpu_reg.InputRegistersPtr[5] = &ug_TS.ts;
//    con_input_regs[CH1] = (s_PWM_data_transfer_t *)mpu_reg.InputRegistersPtr[10];
//    con_input_regs[CH2] = (s_PWM_data_transfer_t *)mpu_reg.InputRegistersPtr[40];
//
//    //version number
//    mpu_reg.InputRegisters[4] = VERSION;
//    //map structures to input regs array for transfer
//    con_input_regs[CH1] = (s_PWM_data_transfer_t *)&mpu_reg.InputRegisters[10];
//    con_input_regs[CH2] = (s_PWM_data_transfer_t *)&mpu_reg.InputRegisters[40];*/
}


void MODBUS_StartTimerSlave(void)
{
	//HAL_TIM_Base_Start_IT(&htim11);
	//TIM_MODBUS_SLAVE->CNT = 0x00;

}

//**************************************************************************************************
// @Function      MODBUS_StopTimerSlave()
//--------------------------------------------------------------------------------------------------
// @Description   Get modbus status variable
//--------------------------------------------------------------------------------------------------
// @Notes
//--------------------------------------------------------------------------------------------------
// @ReturnValue   Status
//--------------------------------------------------------------------------------------------------
// @Parameters    None
//**************************************************************************************************

void MODBUS_StopTimerSlave(void)
{
	//HAL_TIM_Base_Stop_IT(&htim11);
}


