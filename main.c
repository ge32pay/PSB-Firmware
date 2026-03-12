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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    GPIO_TypeDef* port;
    uint16_t pin;
    uint32_t press_start_time;
    uint8_t is_pressed;
    uint8_t long_press_triggered;
    uint32_t last_repeat_time;
} Button_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define V_REF 3300          // Referenzspannung in mV (3,3V)
#define ADC_RES 4095        // 12-Bit Auflösung
#define TEMP_MAX_C       50.0f
#define TEMP_REENABLE_C  48.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
ADC_HandleTypeDef hadc3;
ADC_HandleTypeDef hadc4;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint8_t temp_blocked = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC3_Init(void);
static void MX_ADC4_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ADC RAW Wert auslesen
uint32_t get_ADC_With_Switch(ADC_HandleTypeDef* hadc, uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t rawValue = 0;

    // 1. Kanal-Konfiguration präzise definieren
    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;          // Immer Rang 1 für Single-Conversion
    sConfig.SamplingTime = ADC_SAMPLETIME_19CYCLES_5; // Etwas länger für stabilere Werte bei BMS
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;

    // 2. Kanal sicher konfigurieren
    if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK) {
        return 0;
    }

    // 3. Messung mit kurzem Timeout
    if (HAL_ADC_Start(hadc) == HAL_OK) {
        if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK) {
            rawValue = HAL_ADC_GetValue(hadc);
        }
        HAL_ADC_Stop(hadc);
    }

    return rawValue;
}

//Funktion Messung Batteriespannung
float get_BAT_Voltage_mV(void) {

	float r17 = 33000; // 33k
    float r15 = 68000; // 68k
    uint32_t raw = 0;

    raw = get_ADC_With_Switch(&hadc3, ADC_CHANNEL_12);
    // Spannung am Pin = (raw * V_REF) / ADC_RES
    // Reale Spannung = Pin_Spannung / (R15 / (R15 + R17))
    float voltage_at_pin = (raw * V_REF) / ADC_RES;
    float real_voltage = (voltage_at_pin * (r15 + r17)) / r15; //80 mV Abweichung zu realer Spannung
    return real_voltage;
}

//Funktion Spannungsmessung Externe-Versorgung
float get_EXT_Voltage_mV(void) {

	float r12 = 47000; // 47k
	float r16 = 68000; // 68k
	uint32_t raw = 0;

	raw = get_ADC_With_Switch(&hadc1, ADC_CHANNEL_1);
    // Spannung am Pin = (raw * V_REF) / ADC_RES
    // Reale Spannung = Pin_Spannung / (R12 / (R12 + R16))
    float voltage_at_pin = (raw * V_REF) / ADC_RES;
    float real_voltage = (voltage_at_pin * (r12 + r16)) / r16; //125 mV Abweichung zu realer Spannung
	return real_voltage;
}

//Funktion Temperaturmessung
float get_TEMP_C(void) {

	float voltage_0C = 500; // 500 mV @ 0°C
	float r18 = 20000; //
	float r19 = 10000; //
	uint32_t raw = 0;

	raw = get_ADC_With_Switch(&hadc1, ADC_CHANNEL_6);
    // Spannung am Pin = (raw * V_REF) / ADC_RES
    float voltage_at_pin = (raw * V_REF) / ADC_RES;
    float temperature = ((voltage_at_pin /(1+r18/r19) - voltage_0C)/10);
	return temperature;
}

float get_I_BAT_mA(void) {

	float voltage_0mA = 1250; // ADC misst bei VREF=1.25 V etwa 1.2 V
	float gain = 200; // Gain(INA) = 200
	float r_shunt = 0.01; //10mOhm
	uint32_t raw = 0;

	raw = get_ADC_With_Switch(&hadc2, ADC_CHANNEL_1);
    // Spannung am Pin = (raw * V_REF) / ADC_RES
    float voltage_at_pin = (raw * V_REF) / ADC_RES;
    float current = (voltage_at_pin  - voltage_0mA)/(gain * r_shunt);
	return current;
}

void Button_Process(Button_t *btn, void (*short_press_cb)(void), void (*long_press_cb)(void)) {
    uint8_t current_state = (HAL_GPIO_ReadPin(btn->port, btn->pin) == GPIO_PIN_SET);
    uint32_t now = HAL_GetTick();

    if (current_state && !btn->is_pressed) {
        btn->press_start_time = now;
        btn->is_pressed = 1;
        btn->long_press_triggered = 0;
    }
    else if (current_state && btn->is_pressed) {
        // Wenn länger als 3 Sek gedrückt (dein ursprüngliches long_press Event)
        if (!btn->long_press_triggered && (now - btn->press_start_time) > 3000) {
            if (long_press_cb != NULL) long_press_cb();
            btn->long_press_triggered = 1;
        }

        // AUTO-REPEAT Logik für Brighter/Darker (nur wenn nicht der Power-Button)
        // Hier: Wenn länger als 500ms gedrückt, alle 50ms den Callback feuern
        if ((now - btn->press_start_time) > 500) {
            if (now - btn->last_repeat_time >= 50) {
                btn->last_repeat_time = now;
            }
        }
    }
    else if (!current_state && btn->is_pressed) {
        if (!btn->long_press_triggered) {
            if ((now - btn->press_start_time) > 50) {
                if (short_press_cb != NULL) short_press_cb();
            }
        }
        btn->is_pressed = 0;
    }
}

static const uint16_t soc_lut_mV[101] =
{
    3500, 3510, 3517, 3525, 3534, 3541, 3548, 3554, 3559, 3564,
    3569, 3574, 3579, 3584, 3588, 3592, 3595, 3598, 3602, 3605,
    3608, 3611, 3614, 3617, 3619, 3622, 3625, 3628, 3631, 3634,
    3636, 3639, 3643, 3646, 3649, 3652, 3656, 3660, 3663, 3667,
    3671, 3675, 3680, 3684, 3689, 3693, 3698, 3704, 3709, 3714,
    3720, 3727, 3733, 3741, 3749, 3759, 3769, 3779, 3789, 3798,
    3807, 3815, 3824, 3831, 3839, 3847, 3855, 3863, 3870, 3878,
    3886, 3895, 3903, 3911, 3919, 3928, 3936, 3945, 3954, 3963,
    3971, 3980, 3989, 3999, 4008, 4017, 4026, 4036, 4046, 4055,
    4065, 4075, 4085, 4095, 4105, 4116, 4126, 4137, 4148, 4160,
    4179
};

uint8_t SOC_From_Vbat_mV(uint16_t vbat_mV)
{
    uint8_t best_soc = 0;
    uint16_t best_diff = 0xFFFF;

    if (vbat_mV <= soc_lut_mV[0])
    {
        return 0;
    }

    if (vbat_mV >= soc_lut_mV[100])
    {
        return 100;
    }

    for (uint8_t soc = 0; soc <= 100; soc++)
    {
        uint16_t lut_v = soc_lut_mV[soc];
        uint16_t diff;

        if (vbat_mV >= lut_v)
        {
            diff = vbat_mV - lut_v;
        }
        else
        {
            diff = lut_v - vbat_mV;
        }

        if (diff < best_diff)
        {
            best_diff = diff;
            best_soc = soc;
        }
    }

    return best_soc;
}

int global_dutycycle = 100;

void Update_PWM(int value) {
    global_dutycycle = value;
    if (global_dutycycle > 100) global_dutycycle = 100;
    if (global_dutycycle < 0) global_dutycycle = 0;

    // TIM4 Channel 2 aktualisieren
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, global_dutycycle);
}

// Kurz drücken: 5% Änderung
void Brighter_Short(void) { Update_PWM(global_dutycycle - 5); }
void Darker_Short(void)   { Update_PWM(global_dutycycle + 5); }

// Halten: 1% Änderung (wird über Timer im Loop aufgerufen)
void Brighter_Repeat(void) { Update_PWM(global_dutycycle - 1); }
void Darker_Repeat(void)   { Update_PWM(global_dutycycle + 1); }

// SHDN Toggle für Power Button
void Toggle_SHDN(void) {
    HAL_GPIO_TogglePin(GPIOC, SHDN_Pin);
}
void BAT_Shutdown(void) {
    // Code für 3s Drücken: Batterie komplett trennen
    HAL_GPIO_WritePin(GPIOC, DCH_ENABLE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CH_ENABLE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, BAT_MEAS_EN_Pin, GPIO_PIN_RESET);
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
  float EXT_MEAS = 0;
  float BAT_MEAS = 0;
  float TEMP_MEAS = 0;
  float I_MEAS = 0;
  uint8_t SOC_MEAS = 0;
  Button_t btn_brighter = {GPIOC, BRIGHTER_Pin, 0, 0, 0};
  Button_t btn_darker   = {GPIOC, DARKER_Pin, 0, 0, 0};
  Button_t btn_on_off   = {GPIOA, LED_ON_OFF_BAT_OFF_Pin, 0, 0, 0};
  //uint8_t dch_on = 0;
  //uint8_t dch_en = 0;
  //uint8_t ch_en  = 0;
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_ADC4_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOC, BAT_MEAS_EN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, SHDN_Pin, GPIO_PIN_RESET);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, global_dutycycle);
  BAT_MEAS  = get_BAT_Voltage_mV(); // Nutzt hadc3, Ch 12
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	      // A. Taster-Abfrage: So oft wie möglich (für beste Reaktionszeit)
	      //Button_Process(&btn_brighter, Increase_Brightness, NULL);
	      //Button_Process(&btn_darker,   Decrease_Brightness, NULL);
	      Button_Process(&btn_on_off, Toggle_SHDN, BAT_Shutdown);

	      // --- 2. BRIGHTER BUTTON (Dutycycle runter -> Heller) ---
			static uint32_t bright_timer = 0;
			if (HAL_GPIO_ReadPin(GPIOC, BRIGHTER_Pin) == GPIO_PIN_SET) {
				if (!btn_brighter.is_pressed) {
					btn_brighter.is_pressed = 1;
					btn_brighter.press_start_time = HAL_GetTick();
					Brighter_Short(); // Sofort 5% Sprung bei Flanke
				} else if (HAL_GetTick() - btn_brighter.press_start_time > 500) {
					// Wenn länger als 500ms gedrückt, alle 10ms um 1% ändern
					if (HAL_GetTick() - bright_timer >= 10) {
						Brighter_Repeat();
						bright_timer = HAL_GetTick();
					}
				}
			} else {
				btn_brighter.is_pressed = 0;
			}

			// --- 3. DARKER BUTTON (Dutycycle hoch -> Dunkler) ---
			static uint32_t dark_timer = 0;
			if (HAL_GPIO_ReadPin(GPIOC, DARKER_Pin) == GPIO_PIN_SET) {
				if (!btn_darker.is_pressed) {
					btn_darker.is_pressed = 1;
					btn_darker.press_start_time = HAL_GetTick();
					Darker_Short(); // Sofort 5% Sprung bei Flanke
				} else if (HAL_GetTick() - btn_darker.press_start_time > 500) {
					if (HAL_GetTick() - dark_timer >= 10) {
						Darker_Repeat();
						dark_timer = HAL_GetTick();
					}
				}
			} else {
				btn_darker.is_pressed = 0;
			}

	      // B. Messungen & Logik: Alle 50ms
	      static uint32_t last_adc_time = 0;
	      if (HAL_GetTick() - last_adc_time >= 50)
	      {
	          last_adc_time = HAL_GetTick();

	          // Kanäle werden nacheinander auslesen
	          EXT_MEAS  = get_EXT_Voltage_mV(); // Nutzt hadc1, Ch 1
	          BAT_MEAS  = get_BAT_Voltage_mV(); // Nutzt hadc3, Ch 12
	          TEMP_MEAS = get_TEMP_C();         // Nutzt hadc1, Ch 6
	          I_MEAS    = get_I_BAT_mA();       // Nutzt hadc2, Ch 1
	          SOC_MEAS  = SOC_From_Vbat_mV((uint16_t)(BAT_MEAS + 0.5f)); //Berechnung des SOC Anhand von BAT_MEAS

	          if (TEMP_MEAS > TEMP_MAX_C)
	          {
	              temp_blocked = 1;
	          }
	          else if (TEMP_MEAS < TEMP_REENABLE_C)
	          {
	              temp_blocked = 0;
	          }

          // Schutzlogik B2B
	          if ((BAT_MEAS > 4250) || temp_blocked) {
	              HAL_GPIO_WritePin(GPIOC, CH_ENABLE_Pin, GPIO_PIN_RESET);
	          } else {
	              HAL_GPIO_WritePin(GPIOC, CH_ENABLE_Pin, GPIO_PIN_SET);
	          }

	          if ((BAT_MEAS < 3450) || temp_blocked) {
	              HAL_GPIO_WritePin(GPIOF, DCH_ENABLE_Pin, GPIO_PIN_RESET);
	          } else {
	              HAL_GPIO_WritePin(GPIOF, DCH_ENABLE_Pin, GPIO_PIN_SET);
	          }

	          // Versorgungsumschaltung
			  if (EXT_MEAS > 3700 && BAT_MEAS < 4200) {
				  HAL_GPIO_WritePin(GPIOC, DCH_ON_Pin, GPIO_PIN_RESET);
				  HAL_GPIO_WritePin(GPIOC, CH_ON_Pin, GPIO_PIN_SET);
			  } else if (EXT_MEAS < 3700 && BAT_MEAS > 3500) {
				  HAL_GPIO_WritePin(GPIOC, DCH_ON_Pin, GPIO_PIN_SET);
				  HAL_GPIO_WritePin(GPIOC, CH_ON_Pin, GPIO_PIN_RESET);
			  } else {
				  HAL_GPIO_WritePin(GPIOC, DCH_ON_Pin, GPIO_PIN_RESET);
				  HAL_GPIO_WritePin(GPIOC, CH_ON_Pin, GPIO_PIN_RESET);
			  }

      }
	      //Auslesen der Messwerte in UART
	      static uint32_t last_read_out_time = 0;
		  if (HAL_GetTick() - last_read_out_time >= 1000){
			last_read_out_time = HAL_GetTick();
			char msg[64];
			//Ausgabe Spannung Externe Versorgung an UART
		  	snprintf(msg, sizeof(msg), "5V_MEAS = %.0f mV \r\n", EXT_MEAS);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			//Ausgabe Batteriespannung an UART
			snprintf(msg, sizeof(msg), "VBAT = %.0f mV \r\n", BAT_MEAS);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			//Ausgabe Temperatur an UART
			snprintf(msg, sizeof(msg), "TEMP = %.1f °C \r\n", TEMP_MEAS);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			//Ausgabe Batteriesstrom an UART
			snprintf(msg, sizeof(msg), "I_MEAS = %.0f mA \r\n", I_MEAS);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			snprintf(msg, sizeof(msg), "SOC = %u %%\r\n", SOC_MEAS);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
			// 2. Digitale Pin-Zustände (Logik-Status)
			/*dch_on = (HAL_GPIO_ReadPin(GPIOC, DCH_ON_Pin) == GPIO_PIN_SET);
			dch_en  = (HAL_GPIO_ReadPin(GPIOF, DCH_ENABLE_Pin) == GPIO_PIN_SET);
			ch_en  = (HAL_GPIO_ReadPin(GPIOC, CH_ENABLE_Pin) == GPIO_PIN_SET);;
			snprintf(msg, sizeof(msg), "PINS -> DCH_ON: %d | DCH_EN: %d | CH_EN: %d\r\n\r\n",
					 dch_on, dch_en, ch_en);
			HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);*/
		  }
  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL5;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_ADC12|RCC_PERIPHCLK_ADC34
                              |RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12PLLCLK_DIV1;
  PeriphClkInit.Adc34ClockSelection = RCC_ADC34PLLCLK_DIV1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Common config
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc3, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

}

/**
  * @brief ADC4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC4_Init(void)
{

  /* USER CODE BEGIN ADC4_Init 0 */

  /* USER CODE END ADC4_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC4_Init 1 */

  /* USER CODE END ADC4_Init 1 */

  /** Common config
  */
  hadc4.Instance = ADC4;
  hadc4.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc4.Init.Resolution = ADC_RESOLUTION_12B;
  hadc4.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc4.Init.ContinuousConvMode = DISABLE;
  hadc4.Init.DiscontinuousConvMode = DISABLE;
  hadc4.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc4.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc4.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc4.Init.NbrOfConversion = 1;
  hadc4.Init.DMAContinuousRequests = DISABLE;
  hadc4.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc4.Init.LowPowerAutoWait = DISABLE;
  hadc4.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC4_Init 2 */

  /* USER CODE END ADC4_Init 2 */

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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 19;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 100;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 38400;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_MultiProcessor_Init(&huart2, 0, UART_WAKEUPMETHOD_IDLELINE) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, SHDN_Pin|BAT_MEAS_EN_Pin|CH_ON_Pin|DCH_ON_Pin
                          |CH_ENABLE_Pin|_83_100__Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DCH_ENABLE_GPIO_Port, DCH_ENABLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, _33_50__Pin|_17_33__Pin|_0_17__Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, _50_67__Pin|_67_83__Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : SHDN_Pin BAT_MEAS_EN_Pin CH_ON_Pin DCH_ON_Pin
                           CH_ENABLE_Pin _83_100__Pin */
  GPIO_InitStruct.Pin = SHDN_Pin|BAT_MEAS_EN_Pin|CH_ON_Pin|DCH_ON_Pin
                          |CH_ENABLE_Pin|_83_100__Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : DCH_ENABLE_Pin */
  GPIO_InitStruct.Pin = DCH_ENABLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DCH_ENABLE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : _33_50__Pin _17_33__Pin _0_17__Pin */
  GPIO_InitStruct.Pin = _33_50__Pin|_17_33__Pin|_0_17__Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : _50_67__Pin _67_83__Pin */
  GPIO_InitStruct.Pin = _50_67__Pin|_67_83__Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_ON_OFF_BAT_OFF_Pin */
  GPIO_InitStruct.Pin = LED_ON_OFF_BAT_OFF_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LED_ON_OFF_BAT_OFF_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : BRIGHTER_Pin DARKER_Pin */
  GPIO_InitStruct.Pin = BRIGHTER_Pin|DARKER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
