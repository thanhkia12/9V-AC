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
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#define PR_CLOSED_LOOP      0           // 0: Chạy vòng hở hiệu chuẩn | 1: Chạy vòng kín bộ PR

#define PWM_ARR             3599        // TIM1: 72MHz / (3599 + 1) = 20kHz
#define PWM_HALF_ARR        1800        // Điểm giữa 50% Duty Cycle (0V vi sai)
#define MAX_DELTA_CCR       1650

#define SINE_SAMPLES        100         // TIM2: 5kHz -> 100 mẫu / chu kỳ 50Hz
#define FS_HZ               5000.0f     // Tần số ngắt lấy mẫu 5kHz
#define F0_HZ               50.0f       // Tần số sóng Sin ngõ ra 50Hz

#define V_DC_BUS            15.0f       // Điện áp nguồn DC cấp cầu H (sửa thành 15.0f nếu dùng 15V)
#define V_OUT_RMS_REF       9.7f        // Điện áp AC hiệu dụng mục tiêu (V)
#define V_OUT_PEAK_REF      (V_OUT_RMS_REF * 1.41421356f) // ~12.73V biên độ đỉnh

// Hệ số quy đổi cảm biến điện áp ZMPT101B (Volt thực tế / 1 đơn vị ADC)
#define ZMPT_CALIB_GAIN     0.0125f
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
typedef struct {
    float Kp;
    float Kr;
    float b0, b2;
    float a1, a2;
    float e_n1, e_n2;
    float uR_n1, uR_n2;
    float out_min;
    float out_max;
} PR_Controller;

PR_Controller pr_volt;
float v_ref_table[SINE_SAMPLES];

volatile float zmpt_offset = 2048.0f;   // Tự động đo lại lúc khởi động
volatile float v_fb_debug = 0.0f;       // Theo dõi điện áp phản hồi trên Live Expressions
volatile uint16_t adc_raw_debug = 0;    // Theo dõi giá trị ADC thô (0 - 4095)
volatile uint16_t sample_idx = 0;
volatile uint8_t overcurrent_fault = 0;
uint32_t fault_timestamp = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void PR_Reset(PR_Controller *pr) {
    pr->e_n1  = 0.0f;
    pr->e_n2  = 0.0f;
    pr->uR_n1 = 0.0f;
    pr->uR_n2 = 0.0f;
}

void PR_Init(PR_Controller *pr, float Kp, float Kr, float wc, float f0, float fs, float out_min, float out_max) {
    pr->Kp = Kp;
    pr->Kr = Kr;
    pr->out_min = out_min;
    pr->out_max = out_max;

    double w0_d = 2.0 * 3.141592653589793 * (double)f0;
    double wc_d = (double)wc;
    double Kr_d = (double)Kr;
    double K    = 2.0 * (double)fs;
    double K2   = K * K;
    double w0_2 = w0_d * w0_d;
    double D    = K2 + 2.0 * wc_d * K + w0_2;

    pr->b0 = (float)((2.0 * Kr_d * wc_d * K) / D);
    pr->b2 = -pr->b0;
    pr->a1 = (float)((2.0 * (w0_2 - K2)) / D);
    pr->a2 = (float)((K2 - 2.0 * wc_d * K + w0_2) / D);

    PR_Reset(pr);
}

float PR_Update(PR_Controller *pr, float v_ref, float v_fb) {
    float e  = v_ref - v_fb;
    float uR = pr->b0 * e + pr->b2 * pr->e_n2 - pr->a1 * pr->uR_n1 - pr->a2 * pr->uR_n2;
    float u  = pr->Kp * e + uR;

    if (u > pr->out_max)      u = pr->out_max;
    else if (u < pr->out_min) u = pr->out_min;

    pr->e_n2  = pr->e_n1;
    pr->e_n1  = e;
    pr->uR_n2 = pr->uR_n1;
    pr->uR_n1 = uR;

    return u;
}

void Generate_Ref_Sine_Table(void) {
    for (uint16_t i = 0; i < SINE_SAMPLES; i++) {
        float angle = (2.0f * 3.14159265f * (float)i) / (float)SINE_SAMPLES;
        v_ref_table[i] = V_OUT_PEAK_REF * sinf(angle);
    }
}

// Hàm tự động lấy điểm 0 (DC Offset) của ZMPT101B khi chưa phát xung
void ZMPT_Calibrate_Offset(void) {
    uint32_t sum = 0;
    for (uint16_t i = 0; i < 200; i++) {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 5);
        sum += HAL_ADC_GetValue(&hadc1);
        HAL_Delay(1);
    }
    zmpt_offset = (float)sum / 200.0f;
}

// Hàm đọc giá trị điện áp tức thời (Volt) từ ZMPT101B
float ZMPT_Read_Instant_Voltage(void) {
    // Kích hoạt chuyển đổi nếu ADC chưa chạy liên tục
    if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC) == RESET) {
        HAL_ADC_Start(&hadc1);
    }
    uint16_t raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    adc_raw_debug = raw;
    return ((float)raw - zmpt_offset) * ZMPT_CALIB_GAIN;
}

void System_Recover_From_Break(void) {
    // Lưu ý: Kiểm tra lại chân đọc trạng thái lỗi của bạn (PA6 hay chân BKIN PB12)
    // Nếu cấu hình BRK Polarity = High, hết lỗi khi chân này về mức RESET (LOW)
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET) {
        overcurrent_fault = 0;
        sample_idx = 0;
        PR_Reset(&pr_volt);

        __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
        __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
        __HAL_TIM_MOE_ENABLE(&htim1);
        HAL_TIM_Base_Start_IT(&htim2);

        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */


  Generate_Ref_Sine_Table();
    float v_limit = V_DC_BUS * ((float)MAX_DELTA_CCR / (float)PWM_HALF_ARR);
    PR_Init(&pr_volt, 0.5f, 40.0f, 10.0f, F0_HZ, FS_HZ, -v_limit, v_limit);

    // 1. Hiệu chuẩn phần cứng ADC1 và tự động đo điểm giữa Offset của ZMPT101B
    HAL_ADCEx_Calibration_Start(&hadc1);
    ZMPT_Calibrate_Offset();
    HAL_ADC_Start(&hadc1);

    // 2. Phát xung 4 kênh cầu H trên TIM1 và kích hoạt bảo vệ Break-In (PB12)
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
    __HAL_TIM_MOE_ENABLE(&htim1);

    // 3. Bắt đầu ngắt điều khiển 5kHz trên TIM2
    HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
	  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	      HAL_Delay(500);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2 && !overcurrent_fault) {
        // 1. Lấy điện áp đặt tức thời v_ref[n] (Volt)
        float v_ref = v_ref_table[sample_idx];

        // 2. Đọc điện áp phản hồi tức thời từ ZMPT101B
        float v_fb = ZMPT_Read_Instant_Voltage();
        v_fb_debug = v_fb;

        // 3. Tính toán điện áp điều khiển u_total
#if PR_CLOSED_LOOP
        float u_pr    = PR_Update(&pr_volt, v_ref, v_fb);
        float u_total = v_ref + u_pr;
#else
        float u_total = v_ref;
#endif

        // 4. Quy đổi điện áp điều khiển sang độ rộng xung CCR1, CCR2
        int32_t delta_ccr = (int32_t)((u_total / V_DC_BUS) * (float)PWM_HALF_ARR);

        if (delta_ccr > MAX_DELTA_CCR)  delta_ccr = MAX_DELTA_CCR;
        if (delta_ccr < -MAX_DELTA_CCR) delta_ccr = -MAX_DELTA_CCR;

        uint16_t ccr1 = (uint16_t)(PWM_HALF_ARR + delta_ccr);
        uint16_t ccr2 = (uint16_t)(PWM_HALF_ARR - delta_ccr);

        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr1);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr2);

        // 5. Tăng chỉ số mẫu Sin
        sample_idx++;
        if (sample_idx >= SINE_SAMPLES) {
            sample_idx = 0;
        }
    }
}

void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_BREAK);
        overcurrent_fault = 1;
        fault_timestamp = HAL_GetTick();
        HAL_TIM_Base_Stop_IT(&htim2);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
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
