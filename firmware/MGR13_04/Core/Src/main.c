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
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SYNC_TIMEOUT_MS  	60000UL //czas rejestracji(synchronizacji) modemu z siecia
#define SYNC_CEREG_CHECK_MS 1000UL //czas pomiedzy kolejnymi sprawdzeniami statusu rejestracji modemu w sieci
#define SYNC_RSSI_CHECK_MS  1000UL //czas pomiedzy kolejnymi sprawdzeniami poziomu mocy sygnału
#define RX_BUFFER_SIZE  	200UL //rozmiar bufora odbiorczego
/* USER CODE END PD */


/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
#define RX_BUF_SIZE 256
static uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_len   = 0;
static volatile uint8_t  rx_ready = 0;
static char log_buf[300];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void    LOG(const char *msg);
static void    SIM_Send(const char *cmd);
static int     SIM_ParseCEREG(void);
static uint8_t SIM_WaitForSync(void);
static void    SIM_ReadRSSI(uint32_t sample_num);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * Funkcja callback , odpowiedzialna za wywołanie HAL w momencie gdy DMA
 * odbierze dane przez USART1 i wykryje koniec transmisji.
 * Ustawia rozmiar, na koncu znak konca stringa oraz zmienia flage rx_ready na 1,
 * czyli na gotowe do przetwarzania.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t Size)
{
    if (h->Instance == USART1)
    {
        rx_len         = Size;
        rx_buf[Size]   = '\0';
        rx_ready       = 1;
    }
}

static void LOG(const char *msg)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 1000); /* wysyla logi na terminal przez USART2 zmiana z 500 na 1000*/
}

static void SIM_Send(const char *cmd)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd, strlen(cmd), 1000); /*ujednolicona funkcja do wysylania komend AT do SIM7000 przez USART1 */
}
/* Inicjuje funkcja nową transmisje DMA, nastepnie za pomoca funkcji HAL_UARTEx_ReceiveToIdle_DMA
 * słucha na linii USART1 i czeka na odbior danych. Po czym po czasie timeout_ms
 * sprawdza bufor czy zawiera token (oczekiwany ciag znakow) i zwraca 1 jak wszy
 * stko okej lub 0 jak nie.
 *
 */
static uint8_t SIM_Cmd(const char *cmd, const char *token, uint32_t timeout_ms)
{
    HAL_UART_AbortReceive(&huart1);

    rx_ready = 0;
    rx_len   = 0;
    memset(rx_buf, 0, RX_BUF_SIZE); //czyszczenie bufora przed nowym odbiorem

    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buf, RX_BUF_SIZE - 1);
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT); //opcjonalnie można wyłączyć przerwanie Half-Transfer, jeśli nie jest potrzebne
    SIM_Send(cmd);

    uint32_t t = HAL_GetTick();
    while (!rx_ready && (HAL_GetTick() - t) < timeout_ms) {}

    if (!rx_ready)
        return 0;

    if (strstr((char*)rx_buf, token) != NULL)
        return 1;
    else
        return 0;
}

/*
   SIM_ParseCEREG - Pierwszy etap do usunieciu z buf_lok smieci z poprzednich czynnosci. Potem uzywamy funkcje do wysyłania funkcji SIM_Send zdefiniowana
  wczesniej. Sprawdzamy czy otrzymalismy odpowiedz z tej funkcji jak tak to w buforze  rx_buf posiadamy wartosci az do OK jako nasz
  token wyfyrikający. Nastepnie w tym rx_buf szukamy +CEREG, przesuwamy wskaznik o 7 aby wychaczyc liczbę która potem zwracamy
  do kolejnych funkcji jako stan synchronizacji.
 */
static int SIM_ParseCEREG(void)
{
    if (!SIM_Cmd("AT+CEREG?\r\n", "OK", 3000))
        return -1;

    char *p = strstr((char*)rx_buf, "+CEREG:");
    if (!p)
        return -1;

    p += 7;
    while (*p == ' ') p++;

    char *comma = strchr(p, ',');
    if (comma != NULL)
        return atoi(comma + 1);
    else
        return atoi(p);
}

/*
   SIM_WaitForSync - Czas SYNC_TIMEOUT_MS to 60 sekund aby sie zsynchroniuzował. Bazujac na wyniku z funkcji SIM_PARSECEREG dostajemy cyfre od 1 do 5
    która informuje o stanie w jakim jest. (poządany zazwyczaj 1, 5 tez OK). Jak sie nie uda probuje dalej jak wszystko dobrze
    konczy sie dzialanie funkcji. Wartosci wiadomo pokazuja sie w terminalu USART 2 czyli PC <=> STM32.
*/
static uint8_t SIM_WaitForSync(void)
{
    uint32_t start = HAL_GetTick();
    uint32_t attempt = 0;
    LOG("\r\n=== SYNCHRONIZACJA NB-IoT ===\r\n");

    while ((HAL_GetTick() - start) < 60000UL)
    {
        attempt++;
        int stat = SIM_ParseCEREG();
        snprintf(log_buf, sizeof(log_buf),
                 "[%5lu ms] #%lu CEREG=%d | ",
                 (unsigned long)(HAL_GetTick()-start),
                 (unsigned long)attempt, stat);
        LOG(log_buf);

        switch(stat) {
            case 0: LOG("nie szuka\r\n"); break;
            case 1: LOG("zarejestrowanyY\r\n"); break;
            case 2: LOG("szukanie...\r\n"); break;
            case 3: LOG("odrzucony\r\n"); break;
            case 5: LOG("roaming\r\n"); break;
            default: LOG("blad\r\n"); break;
        }
        if (stat == 1 || stat == 5) { LOG("=== SYNC OK ===\r\n"); return 1; }
        HAL_Delay(1000);
    }
    LOG("=== TIMEOUT ===\r\n");
    return 0;
}
/*
   SIM_ReadRSSI - Jak poprzedniu wyrzucamy smieci. Potem wysylamy AT+CSQ, weryfikacja prawidlowego parsowania. Podobnie jak w CEREG przesuwamy
 wartosc adresu jego na wartosc CSQ. Wydobywamy z Ukladu +CSQ: <rssi>,<ber> jedynie RSSI. I potem za pomoca IF przypisujemy wartosci
 wraz z definicjuja ze strony 53 3.2.16.
   */
static void SIM_ReadRSSI(uint32_t n)
{
    if (!SIM_Cmd("AT+CSQ\r\n", "OK", 500)) {
    	LOG("[CSQ] brak\r\n");
    	return;
    }

    char *p = strstr((char*)rx_buf, "+CSQ:");
    if (!p)
    { LOG("[CSQ] blad parsowania\r\n");
    return;
    }

    p += 5;
    while (*p == ' ') p++;
    int rssi = atoi(p);

    char *comma = strchr(p, ',');
    (void)(comma ? atoi(comma+1) : 99);

    int dbm = 0;
    if      (rssi == 0)               dbm = -115;
    else if (rssi == 1)               dbm = -111;
    else if (rssi >= 2 && rssi <= 30) dbm = -110 + (rssi-2)*2;
    else if (rssi == 31)              dbm = -52;

    const char *q = rssi==99?"nieznany":dbm>=-70?"doskonaly":
                    dbm>=-85?"dobry":dbm>=-100?"dostateczny":
                    dbm>=-113?"slaby":"brak sygnalu";

    snprintf(log_buf, sizeof(log_buf),
             "%lu;%d;%d;%s\r\n",
             (unsigned long)n, rssi,
             rssi==99?0:dbm, q);
    LOG(log_buf);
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(3000);
  LOG("START SIM7000C\r\n");

  // testy czy dostajemy feedback od modulu
  LOG("[SYNC] Synchronizacja...\r\n");
  uint8_t synced = 0;
  for (int i = 0; i < 15; i++) {
	  if (SIM_Cmd("AT\r\n", "OK", 1000))
	  {
	      LOG("[SYNC] Modul odpowiada!\r\n");
	      SIM_Cmd("ATE0\r\n", "OK", 1000);
	      synced = 1;
	      break;
	  }
      snprintf(log_buf, sizeof(log_buf), "[SYNC] proba %d rx='%s'\r\n", i+1, rx_buf);
      LOG(log_buf);
      HAL_Delay(500);
  }
  if (!synced) { LOG("[BLAD] brak odpowiedzi\r\n"); Error_Handler(); }
// config stanu RF,LTE,NB_IoT
  SIM_Cmd("AT+CFUN=0\r\n",  "OK", 5000);
  SIM_Cmd("AT+CNMP=38\r\n", "OK", 3000);
  SIM_Cmd("AT+CMNB=2\r\n",  "OK", 3000);
  SIM_Cmd("AT+CEREG=2\r\n", "OK", 2000);
  SIM_Cmd("AT+CFUN=1\r\n",  "OK", 5000);
  HAL_Delay(5000);

  // test komend i odczyt informacji o module
  LOG("\r\n=== TEST MODULU ===\r\n");

  if (SIM_Cmd("ATI\r\n", "OK", 2000)) {
      snprintf(log_buf, sizeof(log_buf), "INFO: %s\r\n", rx_buf);
      LOG(log_buf);
  }
  if (SIM_Cmd("AT+CGMI\r\n", "OK", 2000)) {
      snprintf(log_buf, sizeof(log_buf), "PRODUCENT: %s\r\n", rx_buf);
      LOG(log_buf);
  }
  if (SIM_Cmd("AT+CGMM\r\n", "OK", 2000)) {
      snprintf(log_buf, sizeof(log_buf), "MODEL: %s\r\n", rx_buf);
      LOG(log_buf);
  }
  if (SIM_Cmd("AT+CPIN?\r\n", "OK", 2000)) {
      snprintf(log_buf, sizeof(log_buf), "SIM: %s\r\n", rx_buf);
      LOG(log_buf);
  }
  LOG("=== KONIEC TESTU ===\r\n\r\n");


  if (!SIM_WaitForSync()) {
      LOG("[BLAD] Brak rejestracji\r\n");
      Error_Handler();

  }

  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
     /*Petla realizujaca wysylanie danych RSSI głównie wczesniej ogarnieto CREG i synchronizacje), pomiary co jedna sekunda czyli 1000ms*/
  uint32_t last_tick = HAL_GetTick();
  uint32_t sample_num = 0;
  while (1) {
      uint32_t now = HAL_GetTick();
      if ((now - last_tick) >= 500UL) {
          last_tick = now;
          sample_num++;
          SIM_ReadRSSI(sample_num);
           if (SIM_Cmd("AT+CPSI?\r\n", "OK", 500)) {
                snprintf(log_buf, sizeof(log_buf), "INFO: %s\r\n", rx_buf);
                LOG(log_buf);
      }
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_Output_GPIO_Port, GPIO_Output_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_Output_Pin */
  GPIO_InitStruct.Pin = GPIO_Output_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_Output_GPIO_Port, &GPIO_InitStruct);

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
