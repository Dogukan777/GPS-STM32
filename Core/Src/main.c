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
	#include "SH1106.h"
	#include "fonts.h"
	#include <string.h>
	#include <stdio.h>
	#include <math.h>
	#include <stdlib.h>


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
	I2C_HandleTypeDef hi2c1;

	UART_HandleTypeDef huart1;

	/* USER CODE BEGIN PV */
	#define MCP_CS_PORT GPIOC
	#define MCP_CS_PIN  GPIO_PIN_0

	static volatile uint32_t can_rx_count = 0;
	static volatile uint8_t  mcp_int_flag = 0;
	static volatile uint8_t gps_rx_ch;

	static char nmea_line[128];
	static volatile uint16_t nmea_idx = 0;

	static volatile uint8_t nmea_ready = 0;
	static volatile uint8_t nmea_sync = 0;
	static char nmea_last[128];

	/* USER CODE END PV */

	/* Private function prototypes -----------------------------------------------*/
	void SystemClock_Config(void);
	static void MX_GPIO_Init(void);
	static void MX_I2C1_Init(void);
	static void MX_USART1_UART_Init(void);
	/* USER CODE BEGIN PFP */
	static volatile uint8_t last_byte = 0xAA;
	static volatile uint32_t zero_cnt = 0;
	static volatile uint32_t uart_err = 0;
	static volatile uint32_t sr_fe = 0, sr_ne = 0, sr_ore = 0;
	static volatile double g_lat = 0.0, g_lon = 0.0, g_alt = 0.0, g_spd = 0.0;
	static volatile int g_fix = 0, g_sats = 0;
	static volatile char g_rmc_status = 'V';
	static uint32_t last_disp_ms = 0;
	static uint8_t page = 0; // 0: LAT/LON, 1: SPD/ALT

	// --- basit token alma (strtok kullanmadan, re-entrant) ---
	static int nmea_get_field(const char* s, int field_index, char* out, int out_sz)
	{
	  // field_index: 0 => "$GNGGA", 1 => time, 2 => lat, ...
	  int idx = 0;
	  const char* p = s;
	  const char* start = s;

	  while (*p && idx < field_index) {
		if (*p == ',') { idx++; start = p + 1; }
		p++;
	  }
	  if (idx != field_index) return 0;

	  // start'tan bir sonraki ',' ya da '*' ya da string sonuna kadar kopyala
	  int n = 0;
	  while (start[n] && start[n] != ',' && start[n] != '*' && n < out_sz - 1) n++;
	  memcpy(out, start, n);
	  out[n] = 0;
	  return 1;
	}

	// --- ddmm.mmmm (lat) / dddmm.mmmm (lon) -> decimal derece ---
	static int nmea_degmin_to_dec(const char* dm, char hemi, double* out_deg)
	{
	  if (!dm || !dm[0]) return 0;
	  double v = atof(dm);
	  int deg = (hemi=='N' || hemi=='S') ? (int)(v / 100.0) : (int)(v / 100.0);
	  double min = v - (deg * 100.0);
	  double dec = (double)deg + (min / 60.0);
	  if (hemi == 'S' || hemi == 'W') dec = -dec;
	  *out_deg = dec;
	  return 1;
	}
	static int parse_rmc(const char* line,
	                     double* lat, double* lon,
	                     double* speed_kmh,
	                     char* status)
	{
	  char st[4], lat_s[20], ns[4], lon_s[20], ew[4], spd_s[16];

	  if (!nmea_get_field(line, 2, st, sizeof(st))) return 0;
	  *status = st[0];

	  if (*status != 'A') {
	    *lat = 0.0;
	    *lon = 0.0;
	    *speed_kmh = 0.0;
	    return 1;
	  }

	  nmea_get_field(line, 3, lat_s, sizeof(lat_s));
	  nmea_get_field(line, 4, ns, sizeof(ns));
	  nmea_get_field(line, 5, lon_s, sizeof(lon_s));
	  nmea_get_field(line, 6, ew, sizeof(ew));
	  nmea_get_field(line, 7, spd_s, sizeof(spd_s)); // speed (knot)

	  nmea_degmin_to_dec(lat_s, ns[0], lat);
	  nmea_degmin_to_dec(lon_s, ew[0], lon);

	  double spd_knots = atof(spd_s);
	  *speed_kmh = spd_knots * 1.852;

	  return 1;
	}


	// --- GGA parse ---
	static int parse_gga(const char* line,
						 double* lat, double* lon, double* alt_m,
						 int* fix, int* sats)
	{
	  // 0:$GNGGA 1:time 2:lat 3:N/S 4:lon 5:E/W 6:fix 7:sats 8:hdop 9:alt ...
	  char lat_s[20], ns[4], lon_s[20], ew[4], fix_s[8], sat_s[8], alt_s[16];

	  // Önce fix ve sats oku (lat/lon boş olabilir)
	  if (!nmea_get_field(line, 6, fix_s, sizeof(fix_s))) return 0;
	  if (!nmea_get_field(line, 7, sat_s, sizeof(sat_s))) return 0;

	  *fix  = atoi(fix_s);
	  *sats = atoi(sat_s);

	  // Altitude boş olabilir -> sorun değil
	  if (nmea_get_field(line, 9, alt_s, sizeof(alt_s))) *alt_m = atof(alt_s);
	  else *alt_m = 0.0;

	  // Fix yoksa lat/lon çevirmeye çalışma (FAIL değil!)
	  if (*fix == 0) {
		*lat = 0.0;
		*lon = 0.0;
		return 1;
	  }

	  // Fix varsa lat/lon alanlarını al
	  if (!nmea_get_field(line, 2, lat_s, sizeof(lat_s))) return 0;
	  if (!nmea_get_field(line, 3, ns, sizeof(ns))) return 0;
	  if (!nmea_get_field(line, 4, lon_s, sizeof(lon_s))) return 0;
	  if (!nmea_get_field(line, 5, ew, sizeof(ew))) return 0;

	  // Bazı durumlarda yine boş gelebilir
	  if (!lat_s[0] || !lon_s[0]) return 1;

	  if (!nmea_degmin_to_dec(lat_s, ns[0], lat)) return 0;
	  if (!nmea_degmin_to_dec(lon_s, ew[0], lon)) return 0;

	  return 1;
	}


	/* USER CODE END PFP */

	/* Private user code ---------------------------------------------------------*/
	/* USER CODE BEGIN 0 */
	static volatile uint32_t gps_rx_cnt = 0;


	static void OLED_Print2(const char* l1, const char* l2)
	{
	  SH1106_Fill(0);
	  SH1106_GotoXY(0,0);
	  SH1106_Puts(l1, &Font_7x10, 1);
	  SH1106_GotoXY(0,12);
	  SH1106_Puts(l2, &Font_7x10, 1);
	  SH1106_UpdateScreen();
	}
	static void OLED_PrintLong(const char* s)
	{
	  const int W = 21;     // bir satıra sığan karakter sayısı (gerekirse 20 yap)
	  int len = strlen(s);

	  for (int i = 0; i < len; i += (W*2)) {
		char l1[32], l2[32];
		memset(l1, 0, sizeof(l1));
		memset(l2, 0, sizeof(l2));

		strncpy(l1, s + i, W);
		if (i + W < len) strncpy(l2, s + i + W, W);

		OLED_Print2(l1, l2);
		HAL_Delay(700);   // sayfalar arası süre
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
	  MX_I2C1_Init();
	  MX_USART1_UART_Init();
	  /* USER CODE BEGIN 2 */
	  SH1106_Init();
	  OLED_Print2("BOOT", "GPS UART1 RX");
	  HAL_Delay(300);

	  nmea_idx = 0;
	  nmea_ready = 0;
	  gps_rx_cnt = 0;

	  // UART1 RX interrupt baslat (1 byte)
	  HAL_UART_Receive_IT(&huart1, (uint8_t*)&gps_rx_ch, 1);
	  /* USER CODE END 2 */

	  /* Infinite loop */
	  /* USER CODE BEGIN WHILE */
	  while (1)
	  {

		  if (nmea_ready)
		  {
			  if (!strncmp(nmea_last, "$GNGGA", 6) || !strncmp(nmea_last, "$GPGGA", 6))
			  {
			    double lat=0.0, lon=0.0, alt=0.0;
			    int fix=0, sats=0;

			    if (parse_gga(nmea_last, &lat, &lon, &alt, &fix, &sats))
			    {
			      g_fix  = fix;
			      g_sats = sats;

			      if (fix != 0) {
			        g_lat = lat;
			        g_lon = lon;
			        g_alt = alt;
			      }

			      char l1[24], l2[24];
			      if (fix == 0) {
			        snprintf(l1, sizeof(l1), "NO FIX S:%d", sats);
			        snprintf(l2, sizeof(l2), "WAIT...");
			        OLED_Print2(l1, l2);
			      } else {
			        snprintf(l1, sizeof(l1), "ALT: %.1f m", g_alt);
			        snprintf(l2, sizeof(l2), "SPD: %.1f kmh", g_spd); // <-- SPEED BURADA
			        OLED_Print2(l1, l2);
			        HAL_Delay(1500);
			        snprintf(l1, sizeof(l1), "LAT: %.6f ", g_lat);
			        snprintf(l2, sizeof(l2), "LON: %.6f ", g_lon); // <-- SPEED BURADA
			        OLED_Print2(l1, l2);

			      }

			      HAL_Delay(1500);
			    }
			  }else if (!strncmp(nmea_last, "$GNRMC", 6) || !strncmp(nmea_last, "$GPRMC", 6))
			  {
			    double lat=0.0, lon=0.0, spd=0.0;
			    char st='V';

			    if (parse_rmc(nmea_last, &lat, &lon, &spd, &st))
			    {
			      g_rmc_status = st;
			      g_spd = spd;

			      if (st == 'A') { // geçerliyse lat/lon da güncelleyebilirsin
			        g_lat = lat;
			        g_lon = lon;
			      }
			    }
			  }





		    nmea_ready = 0;
		  }



		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	  }
	  /* USER CODE END 3 */
	}

	/**
	  * @brief System Clock Configuration
	  * @retval None
	  */
	void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
	{
	  if (huart->Instance == USART1)
	  {
	    char c = (char)gps_rx_ch;

	    if (!nmea_ready)
	    {
	      if (!nmea_sync)
	      {
	        if (c == '$') {
	          nmea_sync = 1;
	          nmea_idx = 0;
	          nmea_line[nmea_idx++] = c;
	        }
	      }
	      else
	      {
	        if (c == '\n') {
	          nmea_line[nmea_idx] = 0;
	          strncpy(nmea_last, nmea_line, sizeof(nmea_last));
	          nmea_last[sizeof(nmea_last)-1] = 0;
	          nmea_ready = 1;
	          nmea_sync = 0;
	          nmea_idx = 0;
	        }
	        else if (c != '\r') {
	          if (nmea_idx < sizeof(nmea_line)-1) nmea_line[nmea_idx++] = c;
	          else { nmea_sync = 0; nmea_idx = 0; } // taşarsa reset
	        }
	      }
	    }

	    HAL_UART_Receive_IT(&huart1, (uint8_t*)&gps_rx_ch, 1);
	  }
	}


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
	  hi2c1.Init.ClockSpeed = 100000;
	  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	  hi2c1.Init.OwnAddress1 = 0;
	  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	  hi2c1.Init.OwnAddress2 = 0;
	  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
	  {
		Error_Handler();
	  }
	  /* USER CODE BEGIN I2C1_Init 2 */

	  /* USER CODE END I2C1_Init 2 */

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
	  huart1.Init.BaudRate = 9600;
	  huart1.Init.WordLength = UART_WORDLENGTH_8B;
	  huart1.Init.StopBits = UART_STOPBITS_1;
	  huart1.Init.Parity = UART_PARITY_NONE;
	  huart1.Init.Mode = UART_MODE_TX_RX;
	  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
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
	  __HAL_RCC_GPIOC_CLK_ENABLE();
	  __HAL_RCC_GPIOA_CLK_ENABLE();
	  __HAL_RCC_GPIOB_CLK_ENABLE();

	  /*Configure GPIO pin Output Level */
	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);

	  /*Configure GPIO pin : PC0 */
	  GPIO_InitStruct.Pin = GPIO_PIN_0;
	  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	  /*Configure GPIO pin : PC4 */
	  GPIO_InitStruct.Pin = GPIO_PIN_4;
	  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	  /* EXTI interrupt init*/
	  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
	  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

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
