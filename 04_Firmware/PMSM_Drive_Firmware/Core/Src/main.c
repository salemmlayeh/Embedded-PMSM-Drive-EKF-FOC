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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include <math.h>
#include "ekf.h"
#include <stdio.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

/* USER CODE BEGIN PV */

uint16_t adc_buffer[3];

volatile uint16_t adc_ia = 0;
volatile uint16_t adc_ib = 0;
volatile uint16_t adc_ic = 0;

volatile uint32_t control_counter = 0;

volatile float ia = 0.0f;
volatile float ib = 0.0f;
volatile float ic = 0.0f;

const float adc_offset = 2048.0f;
const float adc_scale = 3.3f / 4095.0f;
const float sensor_gain = 0.1f;
volatile float i_alpha = 0.0f;
volatile float i_beta  = 0.0f;

volatile float id = 0.0f;
volatile float iq = 0.0f;

volatile float theta_e = 0.0f;
const float Ts = 0.00005f;

const float Kp_current = 1.5f;
const float Ki_current = 500.0f;

volatile float id_ref = 0.0f;
volatile float iq_ref = 0.0f;

float integral_d = 0.0f;
float integral_q = 0.0f;

volatile float vd = 0.0f;
volatile float vq = 0.0f;

const float V_limit = 12.0f;
volatile float duty_a = 0.5f;
volatile float duty_b = 0.5f;
volatile float duty_c = 0.5f;
volatile float v_alpha = 0.0f;
volatile float v_beta  = 0.0f;

volatile float va = 0.0f;
volatile float vb = 0.0f;
volatile float vc = 0.0f;

const float Vdc = 24.0f;
EKF_State motor_ekf;

volatile float speed_rpm = 0.0f;
volatile float theta_est = 0.0f;
volatile uint8_t sensorless_enable = 0;
volatile float speed_ref = 750.0f;
volatile uint8_t speed_control_enable = 0;

const float Kp_speed = 0.01f;
const float Ki_speed = 0.1f;
const float Ts_speed = 0.001f;
const float Iq_limit = 2.0f;

float integral_speed = 0.0f;
volatile float current_residual = 0.0f;

volatile uint8_t sensor_fault = 0;
volatile uint8_t overcurrent_fault = 0;
volatile uint8_t fault_latched = 0;

const float residual_limit = 0.5f;
const float current_limit = 5.0f;
char uart_buffer[200];
uint32_t last_uart_tick = 0;
volatile uint32_t execution_cycles = 0;
volatile uint32_t max_execution_cycles = 0;

volatile float execution_us = 0.0f;
volatile float max_execution_us = 0.0f;

volatile uint8_t timing_overrun = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  // Initialize the Extended Kalman Filter
  EKF_Init(&motor_ekf);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  // Existing ADC calibration
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
      Error_Handler();
  }

  // ADC calibration
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
      Error_Handler();
  }

  // Start ADC with DMA
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, 3) != HAL_OK)
  {
      Error_Handler();
  }

  // Start TIM1 for ADC triggering
  if (HAL_TIM_Base_Start(&htim1) != HAL_OK)
  {
      Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */
	  if (HAL_GetTick() - last_uart_tick >= 100U)
	  {
	      last_uart_tick = HAL_GetTick();

	      int len = snprintf(uart_buffer, sizeof(uart_buffer),
	          "RPM:%ld IA:%ld IB:%ld IC:%ld ANG:%ld SF:%u OC:%u FL:%u\r\n",
	          (long)speed_rpm,
	          (long)(ia * 1000.0f),
	          (long)(ib * 1000.0f),
	          (long)(ic * 1000.0f),
	          (long)(theta_est * 57.2957795f),
	          (unsigned int)sensor_fault,
	          (unsigned int)overcurrent_fault,
	          (unsigned int)fault_latched);

	      if (len > 0 && len < sizeof(uart_buffer))
	      {
	          HAL_UART_Transmit(&huart2,
	                            (uint8_t *)uart_buffer,
	                            (uint16_t)len, 20);
	      }
	  }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}


/* USER CODE BEGIN 4 */


/* USER CODE BEGIN 4 */

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        // Start execution-time measurement
        uint32_t start_cycles = DWT->CYCCNT;

        // ADC acquisition
        adc_ia = adc_buffer[0];
        adc_ib = adc_buffer[1];
        adc_ic = adc_buffer[2];

        // Current conversion
        ia = (adc_ia - adc_offset) * adc_scale / sensor_gain;
        ib = (adc_ib - adc_offset) * adc_scale / sensor_gain;
        ic = (adc_ic - adc_offset) * adc_scale / sensor_gain;

        // Current sum residual
        current_residual = fabsf(ia + ib + ic);

        // Sensor fault detection
        if (current_residual > residual_limit)
        {
            sensor_fault = 1;
        }

        // Overcurrent detection
        if (fabsf(ia) > current_limit ||
            fabsf(ib) > current_limit ||
            fabsf(ic) > current_limit)
        {
            overcurrent_fault = 1;
        }

        // Latching protection
        if (sensor_fault || overcurrent_fault)
        {
            fault_latched = 1;
        }

        if (!fault_latched)
        {
            // Clarke transformation
            i_alpha = (2.0f * ia - ib - ic) / 3.0f;
            i_beta = (ib - ic) * 0.577350269f;

            // EKF state estimation
            EKF_Update(&motor_ekf,
                       v_alpha,
                       v_beta,
                       i_alpha,
                       i_beta);

            // Estimated speed and electrical angle
            speed_rpm = motor_ekf.omega_m * 9.549296586f;
            theta_est = motor_ekf.theta_e;

            // Sensorless feedback selection
            if (sensorless_enable)
            {
                theta_e = theta_est;
            }

            // Park transformation
            float cos_theta = cosf(theta_e);
            float sin_theta = sinf(theta_e);

            id =  i_alpha * cos_theta + i_beta * sin_theta;
            iq = -i_alpha * sin_theta + i_beta * cos_theta;

            // Outer speed PI controller - 1 kHz
            if (speed_control_enable && sensorless_enable)
            {
                if (control_counter % 20U == 0U)
                {
                    float error_speed = speed_ref - speed_rpm;

                    integral_speed += Ki_speed *
                                      error_speed * Ts_speed;

                    integral_speed = fmaxf(-Iq_limit,
                                     fminf(Iq_limit, integral_speed));

                    iq_ref = Kp_speed * error_speed + integral_speed;

                    iq_ref = fmaxf(-Iq_limit,
                             fminf(Iq_limit, iq_ref));
                }
            }
            else
            {
                integral_speed = 0.0f;
                iq_ref = 0.0f;
            }

            // Current errors
            float error_d = id_ref - id;
            float error_q = iq_ref - iq;

            // PI integrators
            integral_d += Ki_current * error_d * Ts;
            integral_q += Ki_current * error_q * Ts;

            integral_d = fmaxf(-V_limit,
                         fminf(V_limit, integral_d));

            integral_q = fmaxf(-V_limit,
                         fminf(V_limit, integral_q));

            // PI outputs
            vd = Kp_current * error_d + integral_d;
            vq = Kp_current * error_q + integral_q;

            // Voltage vector saturation
            float magnitude = sqrtf(vd * vd + vq * vq);

            if (magnitude > V_limit)
            {
                vd *= V_limit / magnitude;
                vq *= V_limit / magnitude;
            }

            // Inverse Park transformation
            v_alpha = vd * cos_theta - vq * sin_theta;
            v_beta  = vd * sin_theta + vq * cos_theta;

            // Inverse Clarke transformation
            va = v_alpha;
            vb = -0.5f * v_alpha + 0.8660254f * v_beta;
            vc = -0.5f * v_alpha - 0.8660254f * v_beta;

            // SPWM duty cycles
            duty_a = 0.5f + va / Vdc;
            duty_b = 0.5f + vb / Vdc;
            duty_c = 0.5f + vc / Vdc;

            // Duty-cycle limits
            duty_a = fmaxf(0.0f, fminf(1.0f, duty_a));
            duty_b = fmaxf(0.0f, fminf(1.0f, duty_b));
            duty_c = fmaxf(0.0f, fminf(1.0f, duty_c));

            // PWM timer period
            uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);

            // Update PWM registers
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
                                  (uint32_t)(duty_a * arr));

            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,
                                  (uint32_t)(duty_b * arr));

            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3,
                                  (uint32_t)(duty_c * arr));
        }

        // Timing-overrun detection
        if ((DWT->CYCCNT - start_cycles) >= 8500U)
        {
            timing_overrun = 1;
            fault_latched = 1;
        }

        // Common fault shutdown
        if (fault_latched)
        {
            // Force TIM1 main output disable
            CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);

            sensorless_enable = 0;
            speed_control_enable = 0;

            id_ref = 0.0f;
            iq_ref = 0.0f;

            integral_d = 0.0f;
            integral_q = 0.0f;
            integral_speed = 0.0f;

            vd = 0.0f;
            vq = 0.0f;

            v_alpha = 0.0f;
            v_beta = 0.0f;
        }

        control_counter++;

        // Execution-time measurement
        execution_cycles = DWT->CYCCNT - start_cycles;
        execution_us = execution_cycles / 170.0f;

        // Record maximum execution time
        if (execution_cycles > max_execution_cycles)
        {
            max_execution_cycles = execution_cycles;
            max_execution_us = execution_us;
        }

        // Final deadline check
        if ((DWT->CYCCNT - start_cycles) >= 8500U)
        {
            timing_overrun = 1;
            fault_latched = 1;

            CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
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
