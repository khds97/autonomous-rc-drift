/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "i2c.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "string.h"
#include "stdio.h"
#include "stdlib.h"
#include "MCP4725.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Switch levels. PA1 has a pull-up, PA0 has a pull-down. PA2 is not used any more. */
/* PA1 mode switch: this level means the laptop drives the car. */
#define MODE_LAPTOP_LEVEL     GPIO_PIN_RESET
/* PA0 laptop block switch: this level cuts the laptop off. An unconnected pin reads low (pull-down),
   so a broken wire also gives the car to the operator. */
#define BLOCK_ACTIVE_LEVEL    GPIO_PIN_RESET

#define DAC_VOLT_MAX          3.3f
#define STEER_NEUTRAL_V       1.51f   /* used until the first laptop command arrives */
#define THROTTLE_NEUTRAL_V    1.82f

#define CMD_LINE_MAX          32U
#define CMD_PAIR_TIMEOUT_MS   50U      /* max gap between the two lines of one command */
#define CMD_TIMEOUT_MS        200U     /* laptop mode outputs neutral if no command arrived for this long */

/* Taking the car back from the laptop is the punishment. The report keeps the punishment field at 1
   for this long after the takeover, so a single lost sample cannot hide it. */
#define TAKEOVER_PULSE_MS     200U

#define SAMPLE_PERIOD_MS      10U      /* report rate to the laptop: 100 Hz */
#define TX_LINE_MAX           64U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const int selectPinsA[3] = {GPIO_PIN_6, GPIO_PIN_5, GPIO_PIN_4};
const int selectPinsB[3] = {GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14};
uint16_t adcval[2];
int init_flag;
volatile int mode_flag;          /* PA1 switch: 0 = operator drives, 1 = laptop drives (also selects the mux) */
int punishment_flag;             /* 1 for TAKEOVER_PULSE_MS after the operator took the car back from the laptop */
volatile int laptop_blocked_flag; /* PA0 switch: 1 = laptop commands blocked; if PA1 selects laptop, output neutral */
float steer = STEER_NEUTRAL_V;      /* latest laptop command, written and read in the main loop only */
float throttle = THROTTLE_NEUTRAL_V;
int cmd_valid;                      /* 1 after the first valid command */
uint32_t last_cmd_tick;             /* HAL tick of the last applied command */

/* The USB stack reads the transmit buffer after CDC_Transmit_FS has returned (in the USB interrupt),
   so it must outlive the call: static, and only rewritten when the previous transfer is done. */
static char tx_line[TX_LINE_MAX];
uint32_t sample_seq;                /* counts every sample, sent or not, so the laptop can see gaps */
uint32_t tx_skipped;                /* samples that could not be sent (USB busy or not configured) */
uint32_t next_sample_tick;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
MCP4725 myMCP4725_s;
MCP4725 myMCP4725_t;
float adc_to_voltage (uint16_t adc_reading)
{
	float voltage = ((float) (adc_reading) / 4096) * 3.3;

	return voltage;
}

void setVoltage(float voltage, MCP4725* _MCP4725){
	MCP4725_setVoltage(&_MCP4725, voltage, MCP4725_FAST_MODE, MCP4725_POWER_DOWN_OFF);
}

/* Reads one float token and advances *p. Rejects NaN and values outside the DAC range. */
static int parse_float_token(const char **p, float *out)
{
	char *end;
	float v = strtof(*p, &end);

	if(end == *p) return 0;
	if(v != v || v < 0.0f || v > DAC_VOLT_MAX + 0.001f) return 0;

	*out = v;
	*p = end;
	return 1;
}

static void apply_command(float s, float t)
{
	steer = s;
	throttle = t;
	cmd_valid = 1;
	last_cmd_tick = HAL_GetTick();
}

/* Handles one complete line from the laptop. Accepted formats:
   - two lines, "steer\n" then "throttle\n" (what the laptop sends now)
   - one line, "steer throttle\n"
   A pair is applied only when both values are valid, so the newest complete pair wins. */
static void handle_command_line(const char *line)
{
	static float first_value;
	static int have_first;
	static uint32_t first_tick;

	const char *p = line;
	float a, b;

	if(!parse_float_token(&p, &a)){
		have_first = 0;
		return;
	}

	while(*p == ' ' || *p == '\t') p++;

	if(*p != '\0'){
		/* second value on the same line */
		if(parse_float_token(&p, &b)){
			apply_command(a, b);
		}
		have_first = 0;
		return;
	}

	/* only one value on this line: first or second line of the two-line format */
	uint32_t now = HAL_GetTick();
	if(have_first && (now - first_tick) <= CMD_PAIR_TIMEOUT_MS){
		apply_command(first_value, a);
		have_first = 0;
	}
	else{
		first_value = a;
		first_tick = now;
		have_first = 1;
	}
}

/* Takes the bytes that the USB interrupt stored in the ring buffer, splits them into lines and parses them.
   Runs in the main loop, never in an interrupt. */
static void process_usb_rx(void)
{
	static char line[CMD_LINE_MAX];
	static uint32_t len;
	static int discard;
	static uint32_t last_overflow;
	uint8_t c;

	uint32_t overflow = CDC_Rx_OverflowCount();
	if(overflow != last_overflow){
		/* bytes were lost: drop the partial line so it cannot be parsed as a wrong number */
		last_overflow = overflow;
		len = 0;
		discard = 1;
	}

	while(CDC_Rx_Read(&c)){
		if(c == '\r') continue;

		if(c == '\n'){
			if(!discard && len > 0){
				line[len] = '\0';
				handle_command_line(line);
			}
			len = 0;
			discard = 0;
		}
		else if(len < CMD_LINE_MAX - 1U){
			line[len++] = (char) c;
		}
		else{
			discard = 1;   /* line too long, ignore it up to the next newline */
		}
	}
}

/* Builds one report line and sends it. One line per sample:
   seq \t stm_ms \t steer(V) \t mode \t throttle(V) \t punishment \n
   In operator mode the voltages are the stick readings, in laptop mode the DAC read-back.
   The sample counter always advances, so a sample that cannot be sent shows up as a gap in seq. */
static void send_sample(uint32_t now, int mode, int punishment)
{
	float v_steer, v_throttle;
	uint32_t seq = sample_seq++;

	if(!CDC_Tx_Ready()){
		tx_skipped++;      /* previous transfer still in flight: tx_line must not be touched */
		return;
	}

	if(mode == 0){
		v_steer = adc_to_voltage(adcval[0]);
		v_throttle = adc_to_voltage(adcval[1]);
	}
	else{
		v_steer = MCP4725_getVoltage(&myMCP4725_s);
		v_throttle = MCP4725_getVoltage(&myMCP4725_t);
	}

	int n = snprintf(tx_line, sizeof(tx_line), "%lu\t%lu\t%f\t%d\t%f\t%d\n",
	                 (unsigned long) seq, (unsigned long) now, v_steer, mode, v_throttle, punishment);
	if(n <= 0 || n >= (int) sizeof(tx_line)){
		tx_skipped++;      /* never send a truncated line */
		return;
	}

	if(CDC_Transmit_FS((uint8_t*) tx_line, (uint16_t) n) != USBD_OK){
		tx_skipped++;
	}
}

void select_mode(){

	/* Parse first, then read the clock, so last_cmd_tick can never be newer than now. */
	process_usb_rx();
	uint32_t now = HAL_GetTick();

	/* One snapshot, so the mux and the report cannot disagree if a switch changes in between. */
	int blocked = laptop_blocked_flag;
	/* Keep mode_flag as the selected physical source. If PA0 blocks laptop control
	   while PA1 still selects the laptop DAC path, that path outputs neutral rather
	   than silently switching to the transmitter ADC. */
	int mode = mode_flag;
	int neutral_override = blocked && (mode == 1);
	if(neutral_override){
		/* Discard commands received during the block; require a fresh command after unblock. */
		cmd_valid = 0;
	}

	/* A change from laptop to operator, by the PA1 switch or by the PA0 block, starts the punishment pulse. */
	static int previous_mode;
	static uint32_t punishment_until;
	if(previous_mode == 1 && mode == 0){
		punishment_flag = 1;
		punishment_until = now + TAKEOVER_PULSE_MS;
	}
	else if(punishment_flag && (int32_t)(now - punishment_until) >= 0){
		punishment_flag = 0;
	}
	previous_mode = mode;
	int punishment = punishment_flag;

	if(mode == 0){
		/* operator drives: mux passes the sticks */
		selectMuxPin(0);
	}
	else{
		/* Laptop DAC path selected. PA0 block forces both channels to neutral.
		   Otherwise the existing command watchdog provides the same fallback. */
		float out_steer = steer;
		float out_throttle = throttle;
		if(neutral_override || !cmd_valid || (now - last_cmd_tick) > CMD_TIMEOUT_MS){
			out_steer = STEER_NEUTRAL_V;
			out_throttle = THROTTLE_NEUTRAL_V;
		}

		/* Set the DACs before the mux selects them, so the car never sees a stale voltage. */
		MCP4725_setVoltage(&myMCP4725_s, out_steer, MCP4725_FAST_MODE, MCP4725_POWER_DOWN_OFF);
		MCP4725_setVoltage(&myMCP4725_t, out_throttle, MCP4725_FAST_MODE, MCP4725_POWER_DOWN_OFF);
		selectMuxPin(1);
	}

	/* Fixed report rate. The next time is advanced by the period (not now + period), so it does not drift. */
	if((int32_t)(now - next_sample_tick) >= 0){
		next_sample_tick += SAMPLE_PERIOD_MS;
		if((int32_t)(now - next_sample_tick) >= 0){
			next_sample_tick = now + SAMPLE_PERIOD_MS;   /* fell far behind: resynchronise */
		}
		send_sample(now, mode, punishment);
	}
}

void selectMuxPin(int pin)
{
  for (int i=0; i<3; i++)
  {
    if (pin & (1<<i)){
      HAL_GPIO_WritePin(GPIOA, selectPinsA[i], GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOB, selectPinsB[i], GPIO_PIN_SET);
    }
    else{
      HAL_GPIO_WritePin(GPIOA, selectPinsA[i], GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOB, selectPinsB[i], GPIO_PIN_RESET);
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

  /* Reset of all peripherals and initializes the Flash interface and the Systick. */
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
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);

  HAL_ADC_Start_DMA(&hadc1, &adcval, 2);

  /* The EXTI callback only runs on edges, so read the switches once to start from their real position. */
  laptop_blocked_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == BLOCK_ACTIVE_LEVEL) ? 1 : 0;
  mode_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == MODE_LAPTOP_LEVEL) ? 1 : 0;

  myMCP4725_s = MCP4725_init(&hi2c3, MCP4725A0_ADDR_A00, 3.30);
  myMCP4725_t = MCP4725_init(&hi2c1, MCP4725A0_ADDR_A00, 3.30);
  		// Check the connection:
  if(MCP4725_isConnected(&myMCP4725_s) && MCP4725_isConnected(&myMCP4725_t)){
		/* Print that the DAC is connected */
	}
  else{
	  while (1){}
		/* Print that the DAC is NOT connected */
	}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  select_mode();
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

  /** Initializes the system clock and bus clocks.
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 14;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitTypeDef RCC_ClkInitStruct_unused = {0};
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	/* The callback only stores the switch state. The main loop acts on it, so nothing waits in here. */
	if(GPIO_Pin == GPIO_PIN_0){
		laptop_blocked_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == BLOCK_ACTIVE_LEVEL) ? 1 : 0;
	}
	if(GPIO_Pin == GPIO_PIN_1){
		mode_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == MODE_LAPTOP_LEVEL) ? 1 : 0;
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

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number.
  * @param  file: pointer to the source file
  * @param  line: assert_param error line number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and the source line number,
     ex: printf("Wrong parameters: file %s, line %lu\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
