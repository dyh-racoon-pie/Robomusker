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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bench.h"
#include "yaw_motion.h"
#include <stdio.h>
#include <string.h>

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
static YawMotion yaw_motion;      /* 位置、速度、目标的加减速规划状态 */
static uint32_t last_rx_ms = 0;   /* 最近一次有效命令的时刻 */
static uint32_t last_tick_ms = 0; /* 最近一次运动规划节拍的时刻 */
static char rx_line[40];
static size_t rx_len = 0;
static int latched_move = 0;      /* M单次动作：走完保持，不因串口关闭回中 */

/* 非阻塞调试遥测：主循环把文本放入环形缓冲，USART2 TX中断逐段发送。
 * 这样回传ACK/STATE不会像阻塞式HAL_UART_Transmit那样占用舵机控制节拍。 */
#define TELEMETRY_RING_SIZE 512u
#define TELEMETRY_STATE_PERIOD_MS 200u
static uint8_t telemetry_ring[TELEMETRY_RING_SIZE];
static uint16_t telemetry_head = 0u;  /* 主循环写入位置 */
static uint16_t telemetry_tail = 0u;  /* 已交给HAL发送的位置 */
static volatile uint32_t telemetry_dropped = 0u;
static uint32_t telemetry_rx_ok = 0u;
static uint32_t telemetry_rx_err = 0u;
static uint32_t last_state_ms = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void servo_pulse_us(uint32_t pulse_us)
{
  /* TIM4计数1 MHz时，CCR直接就是脉宽微秒数 */
  if (pulse_us < 500u || pulse_us > 2500u)
  {
    return;
  }
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pulse_us);
}

static uint16_t telemetry_queued(void)
{
  return (uint16_t)((telemetry_head + TELEMETRY_RING_SIZE - telemetry_tail) %
                    TELEMETRY_RING_SIZE);
}

static void telemetry_kick(void);

static void telemetry_send(const char *text, size_t length)
{
  if (length == 0u || length >= TELEMETRY_RING_SIZE ||
      length > (size_t)(TELEMETRY_RING_SIZE - 1u - telemetry_queued()))
  {
    telemetry_dropped++;
    return;
  }
  uint16_t pos = telemetry_head;
  for (size_t i = 0u; i < length; ++i)
  {
    telemetry_ring[pos] = (uint8_t)text[i];
    pos = (uint16_t)((pos + 1u) % TELEMETRY_RING_SIZE);
  }
  /* Publish the complete message only after all bytes are in the ring.
   * A TX-complete interrupt may call telemetry_kick concurrently. */
  telemetry_head = pos;
  telemetry_kick();
}

static void telemetry_kick(void)
{
  if (huart2.gState != HAL_UART_STATE_READY || telemetry_head == telemetry_tail)
  {
    return;
  }
  uint16_t chunk;
  if (telemetry_head > telemetry_tail)
  {
    chunk = (uint16_t)(telemetry_head - telemetry_tail);
  }
  else
  {
    chunk = (uint16_t)(TELEMETRY_RING_SIZE - telemetry_tail);
  }
  if (HAL_UART_Transmit_IT(&huart2, &telemetry_ring[telemetry_tail], chunk) == HAL_OK)
  {
    telemetry_tail = (uint16_t)((telemetry_tail + chunk) % TELEMETRY_RING_SIZE);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    telemetry_kick();
  }
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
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
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  /*Bench console = {0};
  uint8_t byte = 0;
  char reply[BENCH_REPLY_SIZE];
  static const char banner[] = BENCH_BANNER;
  HAL_UART_Transmit(&huart2, (uint8_t *)banner, sizeof banner - 1u, 100);*/

  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  yaw_motion_init(&yaw_motion, 90);
  servo_pulse_us(yaw_motion_pulse_us(&yaw_motion));
  last_rx_ms = HAL_GetTick();
  last_tick_ms = last_rx_ms;
  last_state_ms = last_rx_ms;

  /* USART2 TX中断用于非阻塞遥测；接收仍沿用主循环轮询。 */
  HAL_NVIC_SetPriority(USART2_IRQn, 1u, 0u);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  {
    static const char boot_message[] = "BOOT,EC_ServoBench,telemetry=1,state_hz=5\r\n";
    telemetry_send(boot_message, sizeof boot_message - 1u);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  char tx_msg[144];
  int tx_len = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t ch;

    /* 非阻塞收取USB串口字节，拼成一行 */
    while (HAL_UART_Receive(&huart2, &ch, 1u, 0u) == HAL_OK)
    {
      if (ch == '\r')
      {
        /* 忽略 */
      }
      else if (ch == '\n')
      {
        int y = 0;
        int p = 0;
        int speed_dps = 0;
        rx_line[rx_len] = '\0';

        /* M 目标角 角速度：send.h发来的单次锁存动作 */
        if (rx_len > 0u && rx_line[0] == 'M' &&
            sscanf(rx_line, "M %d %d", &y, &speed_dps) == 2)
        {
          /* 量程扩到名义0..180°，上下限来自yaw_motion.h */
          if (y < YAW_SAFE_MIN_DEG)
          {
            y = YAW_SAFE_MIN_DEG;
          }
          if (y > YAW_SAFE_MAX_DEG)
          {
            y = YAW_SAFE_MAX_DEG;
          }

          /* 指定本次最高角速度；超出范围由规划器夹到1..300°/s */
          yaw_motion_set_speed_dps(&yaw_motion, speed_dps);
          yaw_motion_set_target_deg(&yaw_motion, y);
          latched_move = 1;
          telemetry_rx_ok++;
          tx_len = snprintf(tx_msg, sizeof tx_msg,
                            "ACK,cmd=M,target_mdeg=%ld,max_speed_dps=%ld,rxok=%lu\r\n",
                            (long)y * YAW_POS_MDEG_PER_DEG,
                            (long)(yaw_motion.max_vel_mdeg_per_tick / (int32_t)YAW_CTRL_TICK_MS),
                            (unsigned long)telemetry_rx_ok);
          if (tx_len > 0 && (size_t)tx_len < sizeof tx_msg)
          {
            telemetry_send(tx_msg, (size_t)tx_len);
          }
        }
        /* G yaw pitch：原实时桥接连续刷新；第二项仍为将来pitch预留 */
        else if (rx_len > 0u && rx_line[0] == 'G' &&
                 sscanf(rx_line, "G %d %d", &y, &p) == 2)
        {
          (void)p;
          if (y < YAW_SAFE_MIN_DEG)
          {
            y = YAW_SAFE_MIN_DEG;
          }
          if (y > YAW_SAFE_MAX_DEG)
          {
            y = YAW_SAFE_MAX_DEG;
          }

          /* 流式模式恢复默认300°/s并启用1秒失联回中 */
          yaw_motion_set_speed_dps(&yaw_motion, YAW_MAX_SPEED_DPS);
          yaw_motion_set_target_deg(&yaw_motion, y);
          latched_move = 0;
          last_rx_ms = HAL_GetTick();
          telemetry_rx_ok++;
          tx_len = snprintf(tx_msg, sizeof tx_msg,
                            "ACK,cmd=G,target_mdeg=%ld,max_speed_dps=%ld,rxok=%lu\r\n",
                            (long)y * YAW_POS_MDEG_PER_DEG,
                            (long)(yaw_motion.max_vel_mdeg_per_tick / (int32_t)YAW_CTRL_TICK_MS),
                            (unsigned long)telemetry_rx_ok);
          if (tx_len > 0 && (size_t)tx_len < sizeof tx_msg)
          {
            telemetry_send(tx_msg, (size_t)tx_len);
          }
        }
        else if (rx_len > 0u && strcmp(rx_line, "PING") == 0)
        {
          tx_len = snprintf(tx_msg, sizeof tx_msg, "PONG,t=%lu,rxok=%lu\r\n",
                            (unsigned long)HAL_GetTick(),
                            (unsigned long)telemetry_rx_ok);
          if (tx_len > 0 && (size_t)tx_len < sizeof tx_msg)
          {
            telemetry_send(tx_msg, (size_t)tx_len);
          }
        }
        else if (rx_len > 0u)
        {
          telemetry_rx_err++;
          tx_len = snprintf(tx_msg, sizeof tx_msg, "ERR,reason=BAD_COMMAND,rxerr=%lu\r\n",
                            (unsigned long)telemetry_rx_err);
          if (tx_len > 0 && (size_t)tx_len < sizeof tx_msg)
          {
            telemetry_send(tx_msg, (size_t)tx_len);
          }
        }
        rx_len = 0u;
      }
      else if (rx_len + 1u < sizeof rx_line)
      {
        rx_line[rx_len++] = (char)ch;
      }
      else
      {
        rx_len = 0u;
      }
    }

    uint32_t now = HAL_GetTick();

    /* 流式G命令失联1秒时回中；M单次动作是锁存的，走完保持在目标 */
    if (!latched_move && (now - last_rx_ms) > 1000u)
    {
      yaw_motion_set_target_deg(&yaw_motion, 90);
    }

    /* 每10 ms推进一次：0..180°，最高300°/s，加速度2000°/s²，提前刹车 */
    if ((int32_t)(now - last_tick_ms) >= (int32_t)YAW_CTRL_TICK_MS)
    {
      last_tick_ms += YAW_CTRL_TICK_MS;
      if ((int32_t)(now - last_tick_ms) >= (int32_t)YAW_CTRL_TICK_MS)
      {
        last_tick_ms = now; /* 长时间停顿后不补发一串旧节拍 */
      }
      yaw_motion_step(&yaw_motion);
      servo_pulse_us(yaw_motion_pulse_us(&yaw_motion));
    }

    /* 5Hz周期状态回传：全部整数，无浮点printf开销。 */
    if ((uint32_t)(now - last_state_ms) >= TELEMETRY_STATE_PERIOD_MS)
    {
      last_state_ms += TELEMETRY_STATE_PERIOD_MS;
      if ((uint32_t)(now - last_state_ms) >= TELEMETRY_STATE_PERIOD_MS)
      {
        last_state_ms = now;
      }
      const char *mode = latched_move ? "M" :
          (((uint32_t)(now - last_rx_ms) > 1000u) ? "IDLE" : "G");
      tx_len = snprintf(tx_msg, sizeof tx_msg,
                        "STATE,t=%lu,pos=%ld,target=%ld,vel=%ld,pulse=%lu,mode=%s,rxok=%lu,rxerr=%lu,txdrop=%lu\r\n",
                        (unsigned long)now,
                        (long)yaw_motion.pos_mdeg,
                        (long)yaw_motion.target_mdeg,
                        (long)yaw_motion.vel_mdeg_per_tick,
                        (unsigned long)yaw_motion_pulse_us(&yaw_motion),
                        mode,
                        (unsigned long)telemetry_rx_ok,
                        (unsigned long)telemetry_rx_err,
                        (unsigned long)telemetry_dropped);
      if (tx_len > 0 && (size_t)tx_len < sizeof tx_msg)
      {
        telemetry_send(tx_msg, (size_t)tx_len);
      }
    }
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
