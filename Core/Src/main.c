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
#include <math.h>
#include "lis3dsh.h"
#include "vibration.h"
#include "temperature.h"
#include "ntc.h"
#include "machine_health.h"
#include "app_config.h"
// #include "bsp_gpio.h"
// #include "bsp_spi.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE BEGIN PV */

// Structure to hold the x,y and z values
//typedef struct
//{
//    int16_t x_axis_val;
//    int16_t y_axis_val;
//    int16_t z_axis_val;
//} AccelSampleVal_t;

// Different vibration levels used for alert generation
//typedef enum
//{
//    VIBRATION_NORMAL = 0,
//    VIBRATION_ABNORMAL,
//    VIBRATION_CRITICAL
//} VibrationStatus_t;

// Different temperature levels used for alert generation
//typedef enum
//{
//    TEMPERATURE_NORMAL = 0,
//    TEMPERATURE_ABNORMAL,
//    TEMPERATURE_CRITICAL
//} TemperatureStatus_t;

// Overall machine health status
//typedef enum
//{
//    MACHINE_NORMAL = 0,
//    MACHINE_ABNORMAL,
//    MACHINE_CRITICAL
//} MachineStatus_t;

/* USER CODE END PV */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// #define LIS3DSH_DATA_READY_TIMEOUT      	100            				    // wait time for each sample being ready
//#define LIS3DSH_WHO_AM_I_REG            	0x0F                            // WHO_AM_I register default address
//#define LIS3DSH_EXPECTED_ID             	0x3F           					// WHO_AM_I register default value
//#define LIS3DSH_READ                    	0x80           				    // Setting Bit 7 to 1 for reading
//#define LIS3DSH_CTRL_REG4               	0x20           				    // CTRL_REG4 register default address
//#define LIS3DSH_CTRL_REG4_VALUE         	0x7F           					// CTRL_REG4 value 400 Hz, BDU=1, XYZ enabled
//#define LIS3DSH_OUT_X_L                 	0x28           					// x axis lower bit address
//#define LIS3DSH_CTRL_REG5               	0x24           					// CTRL_REG5 register default address
//#define LIS3DSH_FSCALE_MASK             	(0x07 << 3)    					// Applying FSCALE to set +-2g
//#define LIS3DSH_CTRL_REG6               	0x25           					// CTRL_REG6 register default address
//#define LIS3DSH_ADD_INC                 	(1 << 4)       					// Setting 4th bit to 1 for ADC_INC
//#define LIS3DSH_STATUS_REG              	0x27           					// Default status register address
//#define LIS3DSH_ZYXDA                   	(1 << 3)       					// Setting 3rd bit to 1 to enable ZYXDA (gives 0x08)
//#define LIS3DSH_SENSITIVITY_2G          	0.00006f       					// Configured for a full-scale measurement range of +-2g.
// #define VIBRATION_ABNORMAL_THRESHOLD    	0.1f       	   					// Vibration threshold set for abnormal condition
// #define VIBRATION_CRITICAL_THRESHOLD    	0.8f           					// Vibration threshold set for critical condition
//#define NTC_ADC_TIMEOUT 					10             					// timeout for ADC timeout
//#define NTC_FIXED_RESISTANCE  				10000.0f       					// 10 k ohm resitor value
//#define NTC_ADC_BITS          				12U            					// 12 bit resolution set for ADC
//#define NTC_ADC_COUNTS        				(1U << NTC_ADC_BITS)   			// Total of 4096
//#define NTC_ADC_MAX_COUNT     				(NTC_ADC_COUNTS - 1U)  			// maximum count is 4095
//#define NTC_BETA_CONSTANT         			3950.0f							// B constant value
//#define NTC_REFERENCE_TEMP_K     			298.15f							// TK value Tc = Tk + 273.15
//#define NTC_KELVIN_OFFSET         			273.15f							// Kelvin offset
// #define TEMPERATURE_ABNORMAL_THRESHOLD    	35.0f 							// temp abnormal threshold
// #define TEMPERATURE_CRITICAL_THRESHOLD    	50.0f                           // temp critical threshold
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
// UART_HandleTypeDef huart2;
ADC_HandleTypeDef hadc1;
AccelSampleVal_t accel_samples[NUM_SAMPLES];
VibrationStatus_t vibration_status;
TemperatureStatus_t temperature_status;
MachineStatus_t machine_status;

uint8_t status_reg_value = 0;
//uint8_t ctrl_reg5_value = 0;
//uint8_t ctrl_reg6_value = 0;
uint8_t acquisition_error = 0;
uint8_t capture_complete = 0;
uint32_t capture_count = 0;
uint32_t wait_start_tick = 0;
uint32_t sample_count = 0;

//int32_t sum_x = 0;
//int32_t sum_y = 0;
//int32_t sum_z = 0;
//
//float avg_x = 0.0f;
//float avg_y = 0.0f;
//float avg_z = 0.0f;
//
//float sum_sq_x = 0.0f;
//float sum_sq_y = 0.0f;
//float sum_sq_z = 0.0f;
//
//float rms_x_counts = 0.0f;
//float rms_y_counts = 0.0f;
//float rms_z_counts = 0.0f;
//
//float rms_x_g = 0.0f;
//float rms_y_g = 0.0f;
//float rms_z_g = 0.0f;
//
//float rms_3d_g = 0.0f;

//volatile uint32_t adc_raw_value = 0;
//volatile float ntc_resistance = 0.0f;
//volatile float ntc_temperature_celsius = 0.0f;



/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
// static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//// TODO: Fine tune Timeout and remove using HAL_MAX_DELAY
//// Read the register value of 0x0F (WHO_AM_I) register (ID)
//uint8_t LIS3DSH_ReadRegister(uint8_t reg)
//{
//    uint8_t spi_txData = (uint8_t)(reg | LIS3DSH_READ);               // spi_tx data output = 0x8F (0x0F | 0x80)
//    uint8_t spi_rxData = 0;
//
// 	HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);     // set PE3 pin to LOW
//
//    HAL_SPI_Transmit(&hspi1, &spi_txData, 1, HAL_MAX_DELAY);            // slave receives (0x8F)
//
//    HAL_SPI_Receive(&hspi1, &spi_rxData, 1, HAL_MAX_DELAY);             // master receives (0x3F) which is WHO_AM_I register default value
//
//    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);       // set PE3 pin to HIGH
//
//    return spi_rxData;                                                 // master returns (0x3F)
//}
//
//
//// Write the register of CTRL_REG4 which has the operation of x,y,z axis
//void LIS3DSH_WriteRegister(uint8_t reg, uint8_t data)
//{
//    uint8_t spi_txData[2];
//
//    spi_txData[0] = (uint8_t)(reg & 0x7F);                         // spi_tx data output = 0x20  (0x20 & 0x7F) (0x7f used for write operation)
//    spi_txData[1] = data;                               // data = 0x7F (LIS3DSH_CTRL_REG4_VALUE)
//
//    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);    // set PE3 pin to LOW
//
//    HAL_SPI_Transmit(&hspi1, spi_txData, 2, HAL_MAX_DELAY);     // spi_txData = [0x20, 0x7F] ; 0x20 command_byte , 0x7F data_byte
//
//    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);      // set PE3 pin to HIGH
//}
//
//// Read the LIS3DSH x,y,z axis sensor values
//void LIS3DSH_ReadXYZ(AccelSampleVal_t *sample_val)
//{
//    uint8_t spi_tx_data[7] = {0};
//    uint8_t spi_rx_data[7] = {0};
//
//    spi_tx_data[0] = (uint8_t)(LIS3DSH_OUT_X_L | LIS3DSH_READ);      // Read command: 0x28 | 0x80 = 0xA8.
//
//    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);      // set PE3 pin to LOW
//
//    HAL_SPI_TransmitReceive(&hspi1, spi_tx_data, spi_rx_data, 7, HAL_MAX_DELAY);   // send and receive data simultaneously
//
//    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);       // set PE3 pin to HIGH
//
//    // Convert the raw SPI response into actual signed X, Y and Z acceleration values and
//    // fill the structure with respective x,y,z values by combining both Higher bit [7:0] and lower bit [15:8] data
//    sample_val->x_axis_val = (int16_t)(((uint16_t)spi_rx_data[2] << 8) | spi_rx_data[1]);
//    sample_val->y_axis_val = (int16_t)(((uint16_t)spi_rx_data[4] << 8) | spi_rx_data[3]);
//    sample_val->z_axis_val = (int16_t)(((uint16_t)spi_rx_data[6] << 8) | spi_rx_data[5]);
//}

//// Vibration status mapping based on conditional cases
//static VibrationStatus_t Vibration_Classify(float rms_value)
//{
//    if (rms_value >= VIBRATION_CRITICAL_THRESHOLD)
//    {
//        return VIBRATION_CRITICAL;
//    }
//    else if (rms_value >= VIBRATION_ABNORMAL_THRESHOLD)
//    {
//        return VIBRATION_ABNORMAL;
//    }
//    else
//    {
//        return VIBRATION_NORMAL;
//    }
//}

//// Update LED based on vibration status events
//static void Vibration_UpdateLED(VibrationStatus_t status)
//{
//    switch (status)
//    {
//       case VIBRATION_NORMAL:
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
//           break;
//       case VIBRATION_ABNORMAL:
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
//           break;
//       case VIBRATION_CRITICAL:
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
//           HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
//           break;
//       default:
//           break;
//    }
//}

//// Read directly NTC thermistor ADC value
//static void NTC_ReadADC(void)
//{
//    // Start ADC conversion
//    if (HAL_ADC_Start(&hadc1) != HAL_OK)
//    {
//        Error_Handler();
//    }
//
//    // Wait for conversion completion
//    if (HAL_ADC_PollForConversion(&hadc1, NTC_ADC_TIMEOUT) != HAL_OK)
//    {
//        HAL_ADC_Stop(&hadc1);
//        Error_Handler();
//    }
//
//    // Read the converted ADC value
//    adc_raw_value = HAL_ADC_GetValue(&hadc1);
//
//    // Stop ADC
//    if (HAL_ADC_Stop(&hadc1) != HAL_OK)
//    {
//        Error_Handler();
//    }
//}
//
//// Calculate NTC resistance in ohms from the raw ADC count using voltage divider equation
//static void NTC_CalculateResistance(void)
//{
//    if ((adc_raw_value == 0U) || (adc_raw_value >= NTC_ADC_MAX_COUNT))
//    {
//        Error_Handler();
//        return;
//
//    }
//
//    ntc_resistance = (NTC_FIXED_RESISTANCE * (float)adc_raw_value) /
//                     (NTC_ADC_COUNTS - adc_raw_value);
//}
//
//// Calculate temperature from Beta equation after grabbing NTC resistance
//static void NTC_CalculateTemperature(void)
//{
//    float resistance_ratio;
//    float log_value;
//    float inverse_temperature;
//    float temperature_kelvin;
//
//    // Calculate resistance ratio (R/R0)
//    resistance_ratio = ntc_resistance / NTC_FIXED_RESISTANCE;
//
//    // Calculate natural logarithm of resistance ratio
//    log_value = logf(resistance_ratio);
//
//    // Calculate reciprocal temperature using Beta equation
//    inverse_temperature = (1.0f / NTC_REFERENCE_TEMP_K) + (log_value / NTC_BETA_CONSTANT);
//
//    // Validate reciprocal temperature
//    if (inverse_temperature <= 0.0f)
//    {
//        Error_Handler();
//        return;
//    }
//    // Calculate absolute temperature in Kelvin
//    temperature_kelvin = 1.0f / inverse_temperature;
//
//    // Convert Kelvin to Celsius
//    ntc_temperature_celsius = temperature_kelvin - NTC_KELVIN_OFFSET;
//}
//

// Temperature status mapping based on conditional cases
//static TemperatureStatus_t Temperature_Classify(float temperature)
//{
//    if (temperature >= TEMPERATURE_CRITICAL_THRESHOLD)
//    {
//        return TEMPERATURE_CRITICAL;
//    }
//    else if (temperature >= TEMPERATURE_ABNORMAL_THRESHOLD)
//    {
//        return TEMPERATURE_ABNORMAL;
//    }
//    else
//    {
//        return TEMPERATURE_NORMAL;
//    }
//}


// Determine overall machine condition based on sensor status
//static MachineStatus_t Machine_Classify(VibrationStatus_t vibration, TemperatureStatus_t temperature)
//{
//    if ((vibration == VIBRATION_CRITICAL) || (temperature == TEMPERATURE_CRITICAL))
//    {
//        return MACHINE_CRITICAL;
//    }
//    else if ((vibration == VIBRATION_ABNORMAL) || (temperature == TEMPERATURE_ABNORMAL))
//    {
//        return MACHINE_ABNORMAL;
//    }
//    else
//    {
//        return MACHINE_NORMAL;
//    }
//}
//
//
//// Update LED based on overall machine condition
//static void Machine_UpdateLED(MachineStatus_t status)
//{
//    switch (status)
//    {
//        case MACHINE_NORMAL:
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
//            break;
//
//        case MACHINE_ABNORMAL:
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
//            break;
//
//        case MACHINE_CRITICAL:
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
//            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
//            break;
//        default:
//            break;
//    }
//}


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
  MX_SPI1_Init();
  // MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  LIS3DSH_Init();
  // Identify the accelerometer sensor (0x3F) and configure CTRL_REG4 for calculating acceleration
//  LIS3DSH_ReadRegister(LIS3DSH_WHO_AM_I_REG);
//  LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG4, LIS3DSH_CTRL_REG4_VALUE);
//
//  // Configure acceleration range for +-2G
//  ctrl_reg5_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG5);
//  ctrl_reg5_value = ctrl_reg5_value & (~LIS3DSH_FSCALE_MASK);
//  LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG5, ctrl_reg5_value);
//
//  /* Enable automatic address increment */
//  ctrl_reg6_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG6);
//  ctrl_reg6_value = ctrl_reg6_value|LIS3DSH_ADD_INC;
//  LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG6, ctrl_reg6_value);

//  /* Read back configuration registers */
//  ctrl_reg4_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG4);
//  ctrl_reg5_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG5);
//  ctrl_reg6_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG6);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
//  while(1)
//  {
//	  // Reset variables for every new reading
//	  sample_count = 0;
//	  acquisition_error = 0;
//	  capture_complete = 0;
//	  sum_x = 0;
//	  sum_y = 0;
//	  sum_z = 0;
//	  sum_sq_x = 0.0f;
//	  sum_sq_y = 0.0f;
//	  sum_sq_z = 0.0f;
//
//	  // Loop through till total no of samples to be calculated
//	  while (sample_count < NUM_SAMPLES)
//	  {
//	  	  status_reg_value = 0;
//	  	  wait_start_tick = HAL_GetTick();             // return no of ms elapsed since the HAL tick started.
//
//	  	  // Wait until a new complete XYZ sample is available.
//	  	  while ((status_reg_value & LIS3DSH_ZYXDA) == 0)
//	  	  {
//	  		  // continue polling
//	  		  status_reg_value = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);
//
//	  		  // check if elapsed time has crossed the required timeout for getting next sample
//	  		  if ((HAL_GetTick() - wait_start_tick) >= LIS3DSH_DATA_READY_TIMEOUT)
//	  		  {
//	  			  acquisition_error = 1;
//	  			  break;
//	  		  }
//	  	  }
//
//	  	  if (acquisition_error != 0)
//	  	  {
//	  		  break;
//	  	  }
//
//	  	  // read new sample and store in structure
//	  	  LIS3DSH_ReadXYZ(&accel_samples[sample_count]);
//	  	  sample_count++;
//	    }
//
//	    // Acquisition loop has finished. Calculate mean only if all samples were captured.
//	    if ((acquisition_error == 0) && (sample_count == NUM_SAMPLES))
//	    {
//	  	  // calculate the sum and mean of x,y and z values
//	        for (uint32_t i = 0; i < NUM_SAMPLES; i++)
//	        {
//	            sum_x = sum_x + accel_samples[i].x_axis_val;
//	            sum_y = sum_y + accel_samples[i].y_axis_val;
//	            sum_z = sum_z + accel_samples[i].z_axis_val;
//	        }
//	        avg_x = (float)sum_x / NUM_SAMPLES;
//	        avg_y = (float)sum_y / NUM_SAMPLES;
//	        avg_z = (float)sum_z / NUM_SAMPLES;
//
//	        // calculate the x,y,z deviations and set it close to 0 for grabbing gravitational force value
//	        for (uint32_t i = 0; i < NUM_SAMPLES; i++)
//	        {
//	            float x_deviation = (float)accel_samples[i].x_axis_val - avg_x;
//	            float y_deviation = (float)accel_samples[i].y_axis_val - avg_y;
//	            float z_deviation = (float)accel_samples[i].z_axis_val - avg_z;
//
//	            // squaring the deviations to remove negative values
//	            sum_sq_x = sum_sq_x + (x_deviation * x_deviation);
//	            sum_sq_y = sum_sq_y + (y_deviation * y_deviation);
//	            sum_sq_z = sum_sq_z + (z_deviation * z_deviation);
//	        }
//
//	        // Calculate the mean for RMS values of each x,y and z
//	        rms_x_counts = sqrtf(sum_sq_x / NUM_SAMPLES);
//	        rms_y_counts = sqrtf(sum_sq_y / NUM_SAMPLES);
//	        rms_z_counts = sqrtf(sum_sq_z / NUM_SAMPLES);
//
//	        // square root of RMS values
//	        rms_x_g = rms_x_counts * LIS3DSH_SENSITIVITY_2G;
//	        rms_y_g = rms_y_counts * LIS3DSH_SENSITIVITY_2G;
//	        rms_z_g = rms_z_counts * LIS3DSH_SENSITIVITY_2G;
//
//	        // final combined RMS value calculation
//	        rms_3d_g = sqrtf((rms_x_g * rms_x_g) + (rms_y_g * rms_y_g) + (rms_z_g * rms_z_g));
//
//	        //  Vibration classification
//	        vibration_status = Vibration_Classify(rms_3d_g);
//	        // Fault detection update using LED's
//	        // Vibration_UpdateLED(vibration_status);
//	        // Read NTC thermistor ADC values
//	        NTC_ReadADC();
//	        // Calculate NTC thermistor resistance
//	        NTC_CalculateResistance();
//	        // Calculate temperature using Beta equation based on NTC resistance
//	        NTC_CalculateTemperature();
//
//	        // Temperature classification
//	        temperature_status = Temperature_Classify(ntc_temperature_celsius);
//
//	        // Overall machine fault classification
//	        machine_status = Machine_Classify(vibration_status, temperature_status);
//
//	        // Update machine fault indication using LEDs
//	        Machine_UpdateLED(machine_status);
//
//	        // Continue system heart-beat
//	        // HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);
//	        // All samples for x,y,z calculated
//	        capture_complete = 1;
//	        capture_count++;
//	    }
//	    else
//	    {
//	  	  HAL_Delay(100);
//	    }
//  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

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
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
//static void MX_USART2_UART_Init(void)
//{
//
//  /* USER CODE BEGIN USART2_Init 0 */
//////
//  /* USER CODE END USART2_Init 0 */
//
//  /* USER CODE BEGIN USART2_Init 1 */
//////
//  /* USER CODE END USART2_Init 1 */
////  huart2.Instance = USART2;
////  huart2.Init.BaudRate = 115200;
////  huart2.Init.WordLength = UART_WORDLENGTH_8B;
////  huart2.Init.StopBits = UART_STOPBITS_1;
////  huart2.Init.Parity = UART_PARITY_NONE;
////  huart2.Init.Mode = UART_MODE_TX_RX;
////  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
////  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
//  if (HAL_UART_Init(&huart2) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  /* USER CODE BEGIN USART2_Init 2 */
//////
//  /* USER CODE END USART2_Init 2 */
//
//}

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : LIS3DSH_CS_Pin */
  GPIO_InitStruct.Pin = LIS3DSH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LIS3DSH_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD13 PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  while(1)
  {
	  // Reset acquisition variables
	  sample_count = 0;
	  acquisition_error = 0;
	  capture_complete = 0;

	  // Acquire 400 accelerometer samples
	  while (sample_count < NUM_SAMPLES)
	  {
		  status_reg_value = 0;
		  wait_start_tick = HAL_GetTick();

		  // Wait until new XYZ data is available
		  while ((status_reg_value & LIS3DSH_ZYXDA) == 0)
		  {
			  status_reg_value = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);
			  // Check data ready timeout
			  if ((HAL_GetTick() - wait_start_tick) >= LIS3DSH_DATA_READY_TIMEOUT)
			  {
				  acquisition_error = 1;
				  break;
			  }
		  }

		  if (acquisition_error != 0)
		  {
			  break;
		  }

		  // Read and store XYZ sample
		  LIS3DSH_ReadXYZ(&accel_samples[sample_count]);

		  sample_count++;
	  }

	  // Process only after successful acquisition
	  if ((acquisition_error == 0) && (sample_count == NUM_SAMPLES))
	  {
		  // Calculate vibration RMS
		  rms_3d_g = Vibration_CalculateRMS(accel_samples);

		  if (rms_3d_g >= 0.0f)
		  {
			  // Vibration classification
			  vibration_status = Vibration_Classify(rms_3d_g);

			  capture_complete = 1;
			  capture_count++;
		  }
		  else
		  {
			  acquisition_error = 1;
		  }
	  }

	  // Read NTC thermistor ADC value
	  NTC_ReadADC();
	  // Calculate NTC resistance
	  NTC_CalculateResistance();
	  // Calculate temperature
	  NTC_CalculateTemperature();
	  // Temperature classification
	  temperature_status = Temperature_Classify(ntc_temperature_celsius);

	  // Overall machine classification
	  if ((acquisition_error == 0) && (capture_complete == 1))
	  {
	      machine_status = Machine_Classify(vibration_status, temperature_status);
	      // Update machine fault indication
	      Machine_UpdateLED(machine_status);
	  }

	  osDelay(100);

  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
