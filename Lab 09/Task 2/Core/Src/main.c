/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usb_device.h"
#include <stdio.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#define LSM303AGR_ACC_ADDR_WRITE  0x32  // 0x19 << 1
#define LSM303AGR_ACC_ADDR_READ   0x33  // (0x19 << 1) | 0x01

// LSM303AGR Accelerometer Registers
#define LSM303AGR_CTRL_REG1_A     0x20
#define LSM303AGR_CTRL_REG4_A     0x23
#define LSM303AGR_OUT_X_L_A       0x28
#define LSM303AGR_OUT_X_H_A       0x29
#define LSM303AGR_OUT_Y_L_A       0x2A
#define LSM303AGR_OUT_Y_H_A       0x2B
#define LSM303AGR_OUT_Z_L_A       0x2C
#define LSM303AGR_OUT_Z_H_A       0x2D

// L3G4250D Gyroscope Registers
#define L3G4250D_WHO_AM_I         0x0F
#define L3G4250D_CTRL_REG1        0x20
#define L3G4250D_CTRL_REG4        0x23
#define L3G4250D_OUT_X_L          0x28
#define L3G4250D_OUT_X_H          0x29
#define L3G4250D_OUT_Y_L          0x2A
#define L3G4250D_OUT_Y_H          0x2B
#define L3G4250D_OUT_Z_L          0x2C
#define L3G4250D_OUT_Z_H          0x2D

// Conversion constants
#define RAD_TO_DEG                57.2958
#define ACC_SCALE_FACTOR          3.9    // mg per LSB for normal mode
#define GYRO_SCALE_FACTOR         8.75   // mdps per LSB for 250 dps range
#define GRAVITY  9.81   // m/s²
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Gyroscope CS Pin
#define GYRO_CS_PIN               GPIO_PIN_3
#define GYRO_CS_PORT              GPIOE
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
typedef struct {
    int16_t raw_acc_x, raw_acc_y, raw_acc_z;
    int16_t raw_gyro_x, raw_gyro_y, raw_gyro_z;
    float acc_x, acc_y, acc_z;      // in m/s²
    float gyro_x, gyro_y, gyro_z;   // in dps
    float acc_x_offset, acc_y_offset, acc_z_offset;  // in g units
    float gyro_x_offset, gyro_y_offset, gyro_z_offset;
} SensorData_t;

SensorData_t sensorData = {0};

char uart_buffer[100];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Sensor functions
void Init_LSM303AGR(void);
void Init_L3G4250D(void);
void Read_LSM303AGR(void);
void Read_L3G4250D(void);
void Print_SensorData(void);
void Offset_Calibration(void);

// SPI helper functions
void GYRO_CS_LOW(void);
void GYRO_CS_HIGH(void);
uint8_t SPI_Read_Byte(uint8_t reg);
void SPI_Write_Byte(uint8_t reg, uint8_t value);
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
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  HAL_Delay(100);
  /* USER CODE BEGIN 2 */
   // Initialize sensors
  Init_LSM303AGR();
  Init_L3G4250D();

  HAL_Delay(100);

    // Calibrate offsets
  sprintf(uart_buffer, "Calibrating... Keep sensor stationary!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)uart_buffer, strlen(uart_buffer), 100);
  Offset_Calibration();
  sprintf(uart_buffer, "Calibration complete!\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)uart_buffer, strlen(uart_buffer), 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    Read_LSM303AGR();
    Read_L3G4250D();
    Print_SensorData();
    HAL_Delay(100);
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* Initialize LSM303AGR Accelerometer via I2C --------------------------------*/
void Init_LSM303AGR(void)
{
  uint8_t config_data;
  
  // Enable accelerometer, normal mode, 100 Hz, all axes enabled
  config_data = 0x57;  // 0101 0111: Normal mode, 100Hz, XYZ enabled
  HAL_I2C_Mem_Write(&hi2c1, LSM303AGR_ACC_ADDR_WRITE, LSM303AGR_CTRL_REG1_A, 
                    I2C_MEMADD_SIZE_8BIT, &config_data, 1, 100);
  
  // Set full-scale to ±2g, normal mode
  config_data = 0x00;
  HAL_I2C_Mem_Write(&hi2c1, LSM303AGR_ACC_ADDR_WRITE, LSM303AGR_CTRL_REG4_A, 
                    I2C_MEMADD_SIZE_8BIT, &config_data, 1, 100);
  
  HAL_Delay(10);
}

/* Initialize L3G4250D Gyroscope via SPI -------------------------------------*/
void Init_L3G4250D(void)
{
  uint8_t who_am_i;
  
  GYRO_CS_HIGH();
  HAL_Delay(10);
  
  // Read WHO_AM_I register (should return 0xD3)
  who_am_i = SPI_Read_Byte(L3G4250D_WHO_AM_I);
  sprintf(uart_buffer, "Gyro WHO_AM_I: 0x%02X (expected 0xD3)\r\n", who_am_i);
  HAL_UART_Transmit(&huart1, (uint8_t*)uart_buffer, strlen(uart_buffer), 100);
  
  // Configure CTRL_REG1: Power on, 200Hz ODR, enable all axes
  SPI_Write_Byte(L3G4250D_CTRL_REG1, 0x6F);  // 0110 1111
  
  // Configure CTRL_REG4: 250 dps scale
  SPI_Write_Byte(L3G4250D_CTRL_REG4, 0x00);
  
  HAL_Delay(10);
}
/* Read Accelerometer Data ---------------------------------------------------*/
void Read_LSM303AGR(void)
{
  uint8_t data[2];
  float acc_g_x, acc_g_y, acc_g_z;  // Acceleration in g units
  
  // Read X-axis
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_X_L_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_X_H_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
  sensorData.raw_acc_x = (int16_t)((data[1] << 8) | data[0]);
  
  // Read Y-axis
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Y_L_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Y_H_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
  sensorData.raw_acc_y = (int16_t)((data[1] << 8) | data[0]);
  
  // Read Z-axis
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Z_L_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Z_H_A, 
                   I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
  sensorData.raw_acc_z = (int16_t)((data[1] << 8) | data[0]);
  
  // Convert to g (gravity units) and subtract offset
  acc_g_x = (sensorData.raw_acc_x * ACC_SCALE_FACTOR / 1000.0) - sensorData.acc_x_offset;
  acc_g_y = (sensorData.raw_acc_y * ACC_SCALE_FACTOR / 1000.0) - sensorData.acc_y_offset;
  acc_g_z = (sensorData.raw_acc_z * ACC_SCALE_FACTOR / 1000.0) - sensorData.acc_z_offset;
  
  // Convert from g to m/s² (multiply by gravity constant)
  sensorData.acc_x = acc_g_x * GRAVITY;
  sensorData.acc_y = acc_g_y * GRAVITY;
  sensorData.acc_z = acc_g_z * GRAVITY;
}

/* Read Gyroscope Data -------------------------------------------------------*/
void Read_L3G4250D(void)
{
  uint8_t data_l, data_h;
  
  // Read X-axis
  data_l = SPI_Read_Byte(L3G4250D_OUT_X_L);
  data_h = SPI_Read_Byte(L3G4250D_OUT_X_H);
  sensorData.raw_gyro_x = (int16_t)((data_h << 8) | data_l);
  
  // Read Y-axis
  data_l = SPI_Read_Byte(L3G4250D_OUT_Y_L);
  data_h = SPI_Read_Byte(L3G4250D_OUT_Y_H);
  sensorData.raw_gyro_y = (int16_t)((data_h << 8) | data_l);
  
  // Read Z-axis
  data_l = SPI_Read_Byte(L3G4250D_OUT_Z_L);
  data_h = SPI_Read_Byte(L3G4250D_OUT_Z_H);
  sensorData.raw_gyro_z = (int16_t)((data_h << 8) | data_l);
  
  // Convert to degrees per second (dps)
  sensorData.gyro_x = (sensorData.raw_gyro_x * GYRO_SCALE_FACTOR / 1000.0) - sensorData.gyro_x_offset;
  sensorData.gyro_y = (sensorData.raw_gyro_y * GYRO_SCALE_FACTOR / 1000.0) - sensorData.gyro_y_offset;
  sensorData.gyro_z = (sensorData.raw_gyro_z * GYRO_SCALE_FACTOR / 1000.0) - sensorData.gyro_z_offset;
}

/* Helper function to convert float to string manually */
void float_to_string(float value, char* buffer, int decimal_places)
{
  int int_part = (int)value;
  float decimal_part = value - int_part;
  
  if(decimal_part < 0) decimal_part = -decimal_part;
  
  int multiplier = 1;
  for(int i = 0; i < decimal_places; i++) {
    multiplier *= 10;
  }
  
  int dec_part = (int)(decimal_part * multiplier);
  
  sprintf(buffer, "%d.%0*d", int_part, decimal_places, dec_part);
}

/* Print Sensor Data in CSV Format -------------------------------------------*/
void Print_SensorData(void)
{
  // Alternative: Convert to integers (multiply by 100 to preserve 2 decimal places)
  int acc_x_int = (int)(sensorData.acc_x * 100);
  int acc_y_int = (int)(sensorData.acc_y * 100);
  int acc_z_int = (int)(sensorData.acc_z * 100);
  int gyro_x_int = (int)(sensorData.gyro_x * 100);
  int gyro_y_int = (int)(sensorData.gyro_y * 100);
  int gyro_z_int = (int)(sensorData.gyro_z * 100);
  
  sprintf(uart_buffer, "%d.%02d,%d.%02d,%d.%02d,%d.%02d,%d.%02d,%d.%02d\r\n",
          acc_x_int/100, abs(acc_x_int%100),
          acc_y_int/100, abs(acc_y_int%100),
          acc_z_int/100, abs(acc_z_int%100),
          gyro_x_int/100, abs(gyro_x_int%100),
          gyro_y_int/100, abs(gyro_y_int%100),
          gyro_z_int/100, abs(gyro_z_int%100));
  HAL_UART_Transmit(&huart1, (uint8_t*)uart_buffer, strlen(uart_buffer), 100);
}

/* Calibrate Sensor Offsets --------------------------------------------------*/
void Offset_Calibration(void)
{
  const int num_samples = 20;
  float acc_x_sum = 0, acc_y_sum = 0, acc_z_sum = 0;
  float gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
  
  for(int i = 0; i < num_samples; i++)
  {
    uint8_t data[2];
    int16_t raw_x, raw_y, raw_z;
    
    // Read raw accelerometer data
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_X_L_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_X_H_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
    raw_x = (int16_t)((data[1] << 8) | data[0]);
    
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Y_L_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Y_H_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
    raw_y = (int16_t)((data[1] << 8) | data[0]);
    
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Z_L_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[0], 1, 100);
    HAL_I2C_Mem_Read(&hi2c1, LSM303AGR_ACC_ADDR_READ, LSM303AGR_OUT_Z_H_A, 
                     I2C_MEMADD_SIZE_8BIT, &data[1], 1, 100);
    raw_z = (int16_t)((data[1] << 8) | data[0]);
    
    // Convert to g and accumulate
    acc_x_sum += (raw_x * ACC_SCALE_FACTOR / 1000.0);
    acc_y_sum += (raw_y * ACC_SCALE_FACTOR / 1000.0);
    acc_z_sum += (raw_z * ACC_SCALE_FACTOR / 1000.0);
    
    // Read gyroscope data
    Read_L3G4250D();
    gyro_x_sum += (sensorData.raw_gyro_x * GYRO_SCALE_FACTOR / 1000.0);
    gyro_y_sum += (sensorData.raw_gyro_y * GYRO_SCALE_FACTOR / 1000.0);
    gyro_z_sum += (sensorData.raw_gyro_z * GYRO_SCALE_FACTOR / 1000.0);
    
    HAL_Delay(50);
  }
  
  // Calculate average offsets for accelerometer (in g units)
  // For flat surface: X=0, Y=0, Z=1g (pointing up against gravity)
  sensorData.acc_x_offset = acc_x_sum / num_samples;      // Should be ~0
  sensorData.acc_y_offset = acc_y_sum / num_samples;      // Should be ~0
  sensorData.acc_z_offset = (acc_z_sum / num_samples) - 1.0;  // Remove 1g from Z
  
  // Calculate gyroscope offsets
  sensorData.gyro_x_offset = gyro_x_sum / num_samples;
  sensorData.gyro_y_offset = gyro_y_sum / num_samples;
  sensorData.gyro_z_offset = gyro_z_sum / num_samples;
  
  // Debug: Print offsets
  sprintf(uart_buffer, "Offsets - AccX:%.3f AccY:%.3f AccZ:%.3f\r\n",
          sensorData.acc_x_offset, sensorData.acc_y_offset, sensorData.acc_z_offset);
  HAL_UART_Transmit(&huart1, (uint8_t*)uart_buffer, strlen(uart_buffer), 100);
}

/* SPI Helper Functions ------------------------------------------------------*/
void GYRO_CS_LOW(void)
{
  HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
}

void GYRO_CS_HIGH(void)
{
  HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);
}

uint8_t SPI_Read_Byte(uint8_t reg)
{
  uint8_t tx_data = reg | 0x80;  // Set read bit (MSB = 1)
  uint8_t rx_data;
  
  GYRO_CS_LOW();
  HAL_SPI_Transmit(&hspi1, &tx_data, 1, 100);
  HAL_SPI_Receive(&hspi1, &rx_data, 1, 100);
  GYRO_CS_HIGH();
  
  return rx_data;
}

void SPI_Write_Byte(uint8_t reg, uint8_t value)
{
  uint8_t tx_data[2];
  tx_data[0] = reg & 0x7F;  // Clear write bit (MSB = 0)
  tx_data[1] = value;
  
  GYRO_CS_LOW();
  HAL_SPI_Transmit(&hspi1, tx_data, 2, 100);
  GYRO_CS_HIGH();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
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
  hi2c1.Init.Timing = 0x2000090E;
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
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PE3 LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_3|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
