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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "robot.h"
#include "buzzer.h"        /* 板载蜂鸣器（TIM12_CH2 / PB15） */
#include "usb_device.h"   /* MX_USB_DEVICE_Init() —— USB CDC 虚拟串口 */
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
void MX_FREERTOS_Init(void);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_USART1_UART_Init();
  MX_USART10_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ★ USB CDC 虚拟串口初始化（PC ↔ 主臂板），全工程【只允许调用这一处】。
   * 车端工程里它在 main.c 和 freertos.c 各调了一次，重复调用会让 USBD 句柄被反复重置。 */
  MX_USB_DEVICE_Init();

  /* ★★ 使能板上"对外 5V"输出 —— 达妙 DM-MC02(DM-MC-Board02) 必须显式使能 ★★
   *
   * 依据（官方资料）：
   *   · 说明书《DM-MC-Board02 电机开发板使用说明书 V1.0》§7 PWM 接口原文：
   *     "为这 4 路 PWM 一起提供高达 5V@2A 驱动能力的电源（**该电源为可控，需使能输出后使用**）"；
   *   · §1 电源树："一路可控 DCDC 5V 输出，用于给 **4 路 PWM、一路串口和一路 CAN 接口**供电"；
   *   · 官方原理图：对外 5V 由 DCDC(U10) 产生，其 ENA 由 MCU 信号 `Power_5V_EN` 控制；
   *   · 官方 BSP（yssickjgd/damiao_mc02_bsp, bsp_power.h）定义：
   *         DC5__OUTPUT_GPIO_Port = GPIOC,  DC5__OUTPUT_Pin = GPIO_PIN_15
   *     即 **PC15 = 高  →  对外 5V 开启**；PC14/PC13 对应两路可控 24V 输出。
   *
   * 现象对照：未使能时该 5V 轨不输出，用万用表量 PWM/串口排针的 VCC 只有约 2.1V
   *           （由 MCU 的 TX 等引脚经保护二极管"倒灌"形成的幻电压），
   *           外接模块（无线串口模块等）因无供电而完全不工作。
   *
   * 注：PC13/PC14（DA24V_0/1）为两路可控 24V 输出，本控制器未使用 —— 一并配成推挽输出并保持低电平，
   *     避免引脚悬空导致 PMOS 栅极状态不确定。 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  {
    GPIO_InitTypeDef power_en = {0};
    power_en.Mode  = GPIO_MODE_OUTPUT_PP;
    power_en.Pull  = GPIO_NOPULL;
    power_en.Speed = GPIO_SPEED_FREQ_LOW;

    power_en.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15; /* DC24_1 / DC24_0 / DC5 */
    HAL_GPIO_Init(GPIOC, &power_en);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  /* 24V_OUT1 关 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, GPIO_PIN_RESET);  /* 24V_OUT2 关 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);    /* ★ 对外 5V 开 */
  }

  /* ★ KEY 按键(PA15)：达妙板载按键，配成输入。
   * 功能：按一次 → 六路舵机扭矩使能(锁死)；再按一次 → 失能(回到自由态)。
   * 实际扫描在 AlgorithmTask 里做（见 algorithm_task.c），这里只做引脚配置。
   * 电平极性由 STS_Module.h 的 STS3215_KEY_ACTIVE_LOW 决定，两种极性都已在代码里备好。 */
  sts3215_key_init();

  /* ★ 板载蜂鸣器（buzzer 4kHz → TIM12_CH2 / PB15）。
   * 用途：采集时在主臂板这一侧给出"开始录 / 本条结束 / 该按 PA15"的提示音
   *       —— 小电脑没有蜂鸣器也没有显示屏，操作手戴着主臂手套根本看不到日志。
   * 只做 GPIO/TIM 配置，不发声；实际播放由 0x64 帧触发（见 buzzer.c）。 */
  buzzer_init();

  robot_init();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  /* ★★ HSI48 必须打开 —— 这是 USB OTG HS 在 48MHz 上的时钟源 ★★
   * 依据：usbd_conf.c 的 HAL_PCD_MspInit() 里写的是
   *         PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USB;
   *         PeriphClkInitStruct.UsbClockSelection     = RCC_USBCLKSOURCE_HSI48;
   *       即把 USB 时钟 mux 切到 HSI48。若 HSI48 没使能，等于选了个不跑的时钟，
   *       USB 不会枚举（PC 上不出现 COM 口），而且 HAL 不一定报错 —— 极难排查。
   * 注：HSI48 是芯片内部 RC 振荡器，配合内置 FS PHY 使用，不需要外部晶振/外部 PHY/额外引脚。
   *     （车端 Engineering_Robot_H723_ 也是这么配的，已验证可用。） */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 68;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 6144;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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
