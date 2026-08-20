/*
 * modbus_slave.h
 *
 *  Created on: 4 апр. 2025 г.
 *      Author: UAE
 */

#ifndef INC_MODBUS_SLAVE_H_
#define INC_MODBUS_SLAVE_H_

#define vMAX_PACK_bSIZE         		(200U)  /* Max length of the packet in bytes */

#define HOLDING_REG_START    		    (40000U)
#define HOLDING_REG_QUANTITY_FLASH  	(800)
#define HOLDING_REG_QUANTITY_RAM  		(20)
#define HOLDING_REG_LAST      			(HOLDING_REG_START + HOLDING_REG_QUANTITY_RAM + HOLDING_REG_QUANTITY_FLASH)
#define HOLDING_REG_QUANTITY			HOLDING_REG_QUANTITY_RAM + HOLDING_REG_QUANTITY_FLASH


#define INPUT_REG_START       			(30000U)
#define INPUT_REG_QUANTITY    			(1)
#define INPUT_REG_LAST        			(INPUT_REG_START + INPUT_REG_QUANTITY)

#define HOLDING_REG_START_BOOTLOADER    (1000U)
#define HOLDING_REG_LAST_BOOTLOADER     (20000U)
#define HOLDING_REG_QUANTITY_BOOTLOADER (29000U)

#define CCMRAM_START_ADDR			    (0x10000000)




typedef enum {
	MB_SLAVE_IDLE = 0,
	MB_SLAVE_WAIT_HANDLE
} MODBUS_SLAVE_STATUS;

typedef struct{
	uint8_t       master_id;
	//BAUDRATE_TYPE speed;
	uint32_t      baudrate;
	uint16_t      packet_timeout_us;
}MODBUS_SLAVE_SETTINGS;

typedef struct{
	uint8_t               slaveRxBuf[vMAX_PACK_bSIZE];
	uint8_t               slaveTxBuf[vMAX_PACK_bSIZE];
	uint8_t               transmitQuantity;
	uint8_t               receiveCounter;
	uint8_t               transmitCounter;
	uint8_t               response_quantity;
	uint8_t               response_cnt;
	MODBUS_SLAVE_STATUS   slaveStatus;
	uint8_t               mb_new_data;
	uint16_t              starting_address;
    uint16_t              kolreg;
    MODBUS_SLAVE_SETTINGS settings;
}MODBUS_SLAVE_TYPE;

typedef enum{
		MODBUS_COMMAND_READ_COILS  = 0x01,
		MODBUS_COMMAND_READ_DISCRETE_INPUTS = 0x02,
		MODBUS_COMMAND_READ_HOLDING_REGISTERS = 0x03,
		MODBUS_COMMAND_READ_INPUT_REGISTERS = 0x04,
		MODBUS_COMMAND_WRITE_SINGLE_COIL = 0x05,
		MODBUS_COMMAND_WRITE_SINGLE_REGISTER = 0x06,
		MODBUS_COMMAND_WRITE_MULTIPLE_COILS = 0x0f,
		MODBUS_COMMAND_WRITE_MULTIPLE_REGISTERS = 0x10,
		MODBUS_COMMAND_READ_EVENT_JOURNAL = 0x12,
		MODBUS_COMMAND_READ_PARAM_JOURNAL = 0x13,
		MODBUS_COMMAND_READ_FILE_RECORD  = 0x14,
		MODBUS_CAN_TRANSIT_GBT = 0xFE

}MODBUS_CMD;

typedef struct{
	uint16_t InputRegisters[INPUT_REG_QUANTITY];
	uint16_t HoldingRegisters[HOLDING_REG_QUANTITY_RAM];
} MPU_REG;



void MODBUS_StartTimerSlave();
void MODBUS_StopTimerSlave();
void init_fill_holding_regs();
void process_holding_regs();
void MODBUS_SetSlaveStatus(MODBUS_SLAVE_STATUS status);


extern volatile MPU_REG mpu_reg;

#endif /* INC_MODBUS_SLAVE_H_ */
