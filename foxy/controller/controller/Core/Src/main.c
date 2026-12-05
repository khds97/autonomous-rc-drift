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
/* Level of the PA2 mode switch while the laptop drives the car. With the pull-up, a released switch is high. */
#define MODE_LAPTOP_LEVEL     GPIO_PIN_SET
/* Level of the PA1 punishment switch while a punishment is given. */
#define PUNISH_ACTIVE_LEVEL   GPIO_PIN_RESET

#define DAC_VOLT_MAX          3.3f
#define STEER_NEUTRAL_V       1.525f   /* used until the first laptop command arrives */
#define THROTTLE_NEUTRAL_V    1.815f

#define CMD_LINE_MAX          32U
#define CMD_PAIR_TIMEOUT_MS   50U      /* max gap between the two lines of one command */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const int selectPinsA[3] = {GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5};
const int selectPinsB[3] = {GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14};
uint16_t adcval[2];
int init_flag;
volatile int mode_flag;          /* PA2 switch: 0 = operator drives, 1 = laptop drives (also selects the mux) */
volatile int punishment_flag;    /* PA1 switch: 1 while a punishment is given, reported only */
float steer = STEER_NEUTRAL_V;      /* latest laptop command, written and read in the main loop only */
float throttle = THROTTLE_NEUTRAL_V;
float buffer_[2];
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
			steer = a;
			throttle = b;
		}
		have_first = 0;
		return;
	}

	/* only one value on this line: first or second line of the two-line format */
	uint32_t now = HAL_GetTick();
	if(have_first && (now - first_tick) <= CMD_PAIR_TIMEOUT_MS){
		steer = first_value;
		throttle = a;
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

void select_mode(){

	char adc_readings[32] = "";

	/* One snapshot, so the mux and the report cannot disagree if a switch changes in between. */
	int mode = mode_flag;
	int punishment = punishment_flag;

	process_usb_rx();

	if(mode == 0){
		/* operator drives: mux passes the sticks, report the stick voltages */
		selectMuxPin(0);
		buffer_[0] = adc_to_voltage(adcval[0]);
		buffer_[1] = adc_to_voltage(adcval[1]);
	}
	else{
		/* laptop drives: mux passes the DACs, report what the DACs output */
		selectMuxPin(1);
		MCP4725_setVoltage(&myMCP4725_s, steer, MCP4725_FAST_MODE, MCP4725_POWER_DOWN_OFF);
		MCP4725_setVoltage(&myMCP4725_t, throttle, MCP4725_FAST_MODE, MCP4725_POWER_DOWN_OFF);

		buffer_[0] = MCP4725_getVoltage(&myMCP4725_s);
		buffer_[1] = MCP4725_getVoltage(&myMCP4725_t);
	}

	snprintf(adc_readings, sizeof(adc_readings), "%f\t%d\t%f\t%d\n", buffer_[0], mode, buffer_[1], punishment);

	CDC_Transmit_FS((uint8_t*)adc_readings, strlen(adc_readings));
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
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);

  HAL_ADC_Start_DMA(&hadc1, &adcval, 2);

  /* The EXTI callback only runs on edges, so read the switches once to start from their real position. */
  mode_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == MODE_LAPTOP_LEVEL) ? 1 : 0;
  punishment_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == PUNISH_ACTIVE_LEVEL) ? 1 : 0;

  myMCP4725_s = MCP4725_init(&hi2c1, MCP4725A0_ADDR_A00, 3.30);
  myMCP4725_t = MCP4725_init(&hi2c3, MCP4725A0_ADDR_A00, 3.30);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == GPIO_PIN_2){
		mode_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == MODE_LAPTOP_LEVEL) ? 1 : 0;
	}
	if(GPIO_Pin == GPIO_PIN_0){
		while(!HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0)){
			if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0)) break;
		}
	}
	if(GPIO_Pin == GPIO_PIN_1){
		punishment_flag = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == PUNISH_ACTIVE_LEVEL) ? 1 : 0;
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
