/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart Guardian Cap (Nucleo-G474RE)
  *                   OPAMP3 + ADC3 + TIM1(HC-SR04) + TIM3(PWM Motor)
  *                   + TIM2_CH3(PWM Buzzer) + I2C1(MPU6050) + CORDIC + FMAC
  *                   + EXTI(SOS) + LPUART1
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "ssd1306.h"
#include "ssd1306_fonts.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_ADDR        (0x68 << 1)
#define MPU6050_PWR_MGMT_1  0x6B
#define MPU6050_ACCEL_XOUT  0x3B

#define ADC_BUF_LEN         16
#define PI_F                3.14159265f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc3;

CORDIC_HandleTypeDef hcordic;

DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

FMAC_HandleTypeDef hfmac;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

/* USER CODE BEGIN PV */
// 1. 系統可調警戒參數 (可透過 LPUART1 終端機即時修改)
volatile float    g_warn_dist_cm   = 80.0f;   // 懸空障礙物警戒距離 (cm)
volatile float    g_fall_angle_deg = 60.0f;   // 跌倒劇烈傾角門檻 (度)
volatile uint16_t g_wear_adc_th    = 350;     // 額頭壓力穿戴門檻 (0~4095)

// 2. 感測器即時狀態
uint16_t          adc3_buf[ADC_BUF_LEN];      // ADC3 DMA 循環緩衝區
volatile uint16_t g_fsr_raw        = 0;       // 原始壓力 ADC 值
volatile uint16_t g_fsr_filtered   = 0;       // 經硬體 FMAC 濾波後的壓力值
volatile uint8_t  g_is_wearing     = 0;       // 1: 正確配戴中, 0: 帽子脫落

// 3. HC-SR04 超音波 Input Capture 變數
volatile uint32_t ic_val1          = 0;
volatile uint32_t ic_val2          = 0;
volatile uint32_t last_echo_tick = 0;
volatile uint8_t  ic_is_first_edge = 1;
volatile float    g_distance_cm    = 200.0f;

// 4. MPU6050 與 CORDIC 傾角變數
float             g_pitch_offset   = 0.0f;
float             g_roll_offset    = 0.0f;
volatile float    g_tilt_angle_deg = 0.0f;

// 5. 警報與按鈕防彈跳狀態
volatile uint8_t  g_buzzer_active  = 0;
volatile uint8_t  g_sos_triggered  = 0;
volatile uint8_t  g_fall_detected  = 0;
volatile uint32_t last_sos_tick    = 0;

// 6. FMAC 輸出變數與 UART 接收緩衝區
static int16_t    fmac_out_q15     = 0;
uint8_t           rx_byte;
char              rx_line[64];
volatile uint8_t  rx_idx           = 0;
volatile uint8_t  rx_cmd_ready     = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC1_Init(void);
static void MX_CORDIC_Init(void);
static void MX_FMAC_Init(void);
static void MX_I2C1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_TIM7_Init(void);
/* USER CODE BEGIN PFP */
void Buzzer_SetTone(uint32_t freq_hz);
void Buzzer_Stop(void);
void Vibration_SetDuty(uint16_t duty_0_to_999);
void HCSR04_Trigger(void);
void MPU6050_Init(void);
void MPU6050_ReadTilt_CORDIC(float *pitch, float *roll);
void FMAC_Filter_Setup(void);
uint16_t FMAC_Process_Sample(uint16_t raw_sample);
void UART_Print(const char *msg);
void UART_ParseCommand(char *cmd);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 動態調整 TIM2_CH3 (PB10 / D6) PWM 頻率以驅動無源蜂鳴器
void Buzzer_SetTone(uint32_t freq_hz) {
    if (freq_hz < 100) freq_hz = 100;
    if (freq_hz > 5000) freq_hz = 5000;

    uint32_t arr = (1000000UL / freq_hz) - 1;
    __HAL_TIM_SET_AUTORELOAD(&htim2, arr);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, arr / 2);
    __HAL_TIM_SET_COUNTER(&htim2, 0); // 直接歸零計數器，避免 arr 縮小時卡死無聲

    if (!g_buzzer_active) {
        HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
        g_buzzer_active = 1;
    }
}

void Buzzer_Stop(void) {
    if (g_buzzer_active) {
        HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
        g_buzzer_active = 0;
    }
}

// 控制額頭震動馬達強度 (0 ~ 999)
void Vibration_SetDuty(uint16_t duty_0_to_999) {
    if (duty_0_to_999 > 999) duty_0_to_999 = 999;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty_0_to_999);
}

// 觸發 HC-SR04 超音波發射 10us 脈衝
void HCSR04_Trigger(void) {
    ic_is_first_edge = 1;
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    for (volatile int i = 0; i < 450; i++) { __NOP(); }
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

// 初始化 MPU6050 喚醒感測器
void MPU6050_Init(void) {
    uint8_t wake_cmd = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &wake_cmd, 1, 100);
}

// 利用 STM32G474 硬體 CORDIC 加速器計算俯仰角 (Pitch) 與翻滾角 (Roll)
void MPU6050_ReadTilt_CORDIC(float *pitch, float *roll) {
    uint8_t raw[6];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_ACCEL_XOUT, 1, raw, 6, 50) != HAL_OK) {
        return;
    }

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

    CORDIC_ConfigTypeDef sConfig;
    sConfig.Function  = CORDIC_FUNCTION_PHASE;
    sConfig.Precision = CORDIC_PRECISION_6CYCLES;
    sConfig.Scale     = CORDIC_SCALE_0;
    sConfig.NbWrite   = CORDIC_NBWRITE_2;
    sConfig.NbRead    = CORDIC_NBREAD_1;
    sConfig.InSize    = CORDIC_INSIZE_32BITS;
    sConfig.OutSize   = CORDIC_OUTSIZE_32BITS;
    HAL_CORDIC_Configure(&hcordic, &sConfig);

    int32_t in_buf[2];
    int32_t out_phase = 0;

    // 計算 Pitch = atan2(ax, az)
    in_buf[0] = (int32_t)(((float)az / 32768.0f) * 2147483647.0f);
    in_buf[1] = (int32_t)(((float)ax / 32768.0f) * 2147483647.0f);
    HAL_CORDIC_Calculate(&hcordic, in_buf, &out_phase, 1, 10);
    *pitch = ((float)out_phase / 2147483648.0f) * 180.0f;

    // 計算 Roll = atan2(ay, az)
    in_buf[0] = (int32_t)(((float)az / 32768.0f) * 2147483647.0f);
    in_buf[1] = (int32_t)(((float)ay / 32768.0f) * 2147483647.0f);
    HAL_CORDIC_Calculate(&hcordic, in_buf, &out_phase, 1, 10);
    *roll = ((float)out_phase / 2147483648.0f) * 180.0f;
}

// 初始化硬體 FMAC (4階 FIR 低通濾波器，抑制壓力片瞬間雜訊防誤報)
void FMAC_Filter_Setup(void) {
    FMAC_FilterConfigTypeDef sFmacConfig;
    int16_t fir_coeffs[4] = { 8192, 8192, 8192, 8192 };
    int16_t preload_x[4]  = { 0, 0, 0, 0 };
    uint16_t out_size     = 1;

    sFmacConfig.InputBaseAddress  = 0;
    sFmacConfig.InputBufferSize   = 16;
    sFmacConfig.InputThreshold    = FMAC_THRESHOLD_1;
    sFmacConfig.CoeffBaseAddress  = 16;
    sFmacConfig.CoeffBufferSize   = 4;
    sFmacConfig.OutputBaseAddress = 20;
    sFmacConfig.OutputBufferSize  = 16;
    sFmacConfig.OutputThreshold   = FMAC_THRESHOLD_1;
    sFmacConfig.pCoeffA           = NULL;
    sFmacConfig.CoeffASize        = 0;
    sFmacConfig.pCoeffB           = fir_coeffs;
    sFmacConfig.CoeffBSize        = 4;
    sFmacConfig.Filter            = FMAC_FUNC_CONVO_FIR;
    sFmacConfig.InputAccess       = FMAC_BUFFER_ACCESS_POLLING;
    sFmacConfig.OutputAccess      = FMAC_BUFFER_ACCESS_POLLING;
    sFmacConfig.Clip              = FMAC_CLIP_ENABLED;
    sFmacConfig.P                 = 4;
    sFmacConfig.Q                 = 0;
    sFmacConfig.R                 = 0;

    HAL_FMAC_FilterConfig(&hfmac, &sFmacConfig);
    HAL_FMAC_FilterPreload(&hfmac, preload_x, 4, NULL, 0);
    HAL_FMAC_FilterStart(&hfmac, &fmac_out_q15, &out_size);
}

uint16_t FMAC_Process_Sample(uint16_t raw_sample) {
    int16_t in_q15   = (int16_t)(raw_sample << 3);
    uint16_t in_size = 1;

    HAL_FMAC_AppendFilterData(&hfmac, &in_q15, &in_size);
    HAL_FMAC_PollFilterData(&hfmac, 5);

    int16_t res = fmac_out_q15;
    if (res < 0) res = 0;
    return (uint16_t)(res >> 3);
}

void UART_Print(const char *msg) {
    HAL_UART_Transmit(&hlpuart1, (uint8_t*)msg, strlen(msg), 100);
}

// 解析電腦端傳來的調參指令
void UART_ParseCommand(char *cmd) {
    char reply[80];
    if (strncmp(cmd, "DIST=", 5) == 0) {
        g_warn_dist_cm = strtof(cmd + 5, NULL);
        snprintf(reply, sizeof(reply), "[OK] Warn Distance set to %.1f cm\r\n", g_warn_dist_cm);
        UART_Print(reply);
    } else if (strncmp(cmd, "ANGLE=", 6) == 0) {
        g_fall_angle_deg = strtof(cmd + 6, NULL);
        snprintf(reply, sizeof(reply), "[OK] Fall Angle Threshold set to %.1f deg\r\n", g_fall_angle_deg);
        UART_Print(reply);
    } else if (strncmp(cmd, "WEAR=", 5) == 0) {
        g_wear_adc_th = (uint16_t)atoi(cmd + 5);
        snprintf(reply, sizeof(reply), "[OK] Wear Pressure Threshold set to %u\r\n", g_wear_adc_th);
        UART_Print(reply);
    } else if (strncmp(cmd, "RESET", 5) == 0) {
        g_sos_triggered = 0;
        g_fall_detected = 0;
        Buzzer_Stop();
        Vibration_SetDuty(0);
        UART_Print("[OK] Alarm Cleared & System Reset\r\n");
    } else {
        UART_Print("[INFO] Commands: DIST=80 | ANGLE=60 | WEAR=800 | RESET\r\n");
    }
}

/* --- 中斷回呼函式區 --- */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        if (ic_is_first_edge) {
            ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            ic_is_first_edge = 0;
        } else {
            ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            uint32_t diff = (ic_val2 >= ic_val1) ? (ic_val2 - ic_val1) : (65535 - ic_val1 + ic_val2);
            float dist = (float)diff * 0.01715f;
            if (dist >= 2.0f && dist <= 400.0f) {
                g_distance_cm  = (g_distance_cm * 0.6f) + (dist * 0.4f);
                last_echo_tick = HAL_GetTick();
            } else {
                g_distance_cm  = 200.0f;
                last_echo_tick = HAL_GetTick();
            }
            ic_is_first_edge = 1;
        }
    }
}

// 藍色 USER 按鈕中斷 (含 250ms 防彈跳)
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_13) {
        uint32_t now = HAL_GetTick();
        if (now - last_sos_tick > 250) {
            last_sos_tick = now;
            g_sos_triggered = !g_sos_triggered;
            if (!g_sos_triggered) {
                g_fall_detected = 0;
                Buzzer_Stop();
                Vibration_SetDuty(0);
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == LPUART1) {
        if (rx_byte == '\r' || rx_byte == '\n') {
            if (rx_idx > 0) {
                rx_line[rx_idx] = '\0';
                rx_cmd_ready = 1;
                rx_idx = 0;
            }
        } else if (rx_idx < sizeof(rx_line) - 1) {
            rx_line[rx_idx++] = (char)rx_byte;
        }
        HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
    }
}
// TIM7 定時中斷回呼 (每 500ms 觸發一次，翻轉板載綠燈作為系統心跳指示)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM7) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); // 翻轉 Nucleo-G474RE 板載綠燈 LD2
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
  MX_ADC3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_DAC1_Init();
  MX_CORDIC_Init();
  MX_FMAC_Init();
  MX_I2C1_Init();
  MX_LPUART1_UART_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  FMAC_Filter_Setup();
  MPU6050_Init();
  ssd1306_Init();

  //HAL_OPAMP_Start(&hopamp3);
  HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
  //HAL_ADC_Start_DMA(&hadc3, (uint32_t*)adc3_buf, ADC_BUF_LEN);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);

  // 開機自我測試：震動馬達與蜂鳴器同步運作 0.6 秒
  Vibration_SetDuty(900);
  Buzzer_SetTone(1200);
  HAL_Delay(600);
  Vibration_SetDuty(0);
  Buzzer_Stop();

  // 抓取開機水平基準角
  MPU6050_ReadTilt_CORDIC(&g_pitch_offset, &g_roll_offset);

  UART_Print("\r\n=== Smart Guardian Cap System Ready ===\r\n");
  UART_Print("Commands: DIST=80 | ANGLE=60 | WEAR=800 | RESET\r\n");

  uint32_t last_ultrasonic_tick = 0;
  uint32_t last_print_tick      = 0;

  HAL_TIM_Base_Start_IT(&htim7); // 啟動 TIM7 定時中斷 (500ms 心跳燈)
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    // 1. 處理電腦終端機指令
    if (rx_cmd_ready) {
        rx_cmd_ready = 0;
        UART_ParseCommand(rx_line);
    }

    // 2. 直接啟動並讀取 ADC3 數值 (最穩定、不依賴 DMA 與 FMAC)
        HAL_ADC_Start(&hadc3);
        if (HAL_ADC_PollForConversion(&hadc3, 10) == HAL_OK) {
            g_fsr_raw = (uint16_t)HAL_ADC_GetValue(&hadc3);
        }
        HAL_ADC_Stop(&hadc3);   // <--- 就是加在這裡！
        g_fsr_filtered = g_fsr_raw;
        g_is_wearing = (g_fsr_filtered >= g_wear_adc_th) ? 1 : 0;

    // 3. 每 60ms 觸發一次超音波測距
        if (now - last_ultrasonic_tick >= 60) {
            last_ultrasonic_tick = now;
            HCSR04_Trigger();
        }
        if (now - last_echo_tick >= 180) {
            g_distance_cm = 200.0f;
        }

    // 4. 讀取 MPU6050 並交由硬體 CORDIC 計算傾角
    float cur_pitch = 0.0f, cur_roll = 0.0f;
    MPU6050_ReadTilt_CORDIC(&cur_pitch, &cur_roll);
    float d_pitch = fabsf(cur_pitch - g_pitch_offset);
    float d_roll  = fabsf(cur_roll  - g_roll_offset);
    g_tilt_angle_deg = (d_pitch > d_roll) ? d_pitch : d_roll;

    // 5. 跌倒脫落偵測
    if (!g_is_wearing && (g_tilt_angle_deg >= g_fall_angle_deg)) {
        g_fall_detected = 0;
    }

    // 6. 多重回饋輸出決策 (SOS/跌倒 > 距離預警 > 安全待機)
        static uint32_t last_beep_tick = 0;
        static uint8_t  beep_state     = 0;

        if (g_sos_triggered) {
            if ((now / 300) % 2 == 0) {
                Buzzer_SetTone(1250);
            } else {
                Buzzer_SetTone(950);
            }
            Vibration_SetDuty(999);
        }
        else if (g_is_wearing && (g_distance_cm <= g_warn_dist_cm)) {
                    float ratio = 1.0f - (g_distance_cm / g_warn_dist_cm);
                    if (ratio < 0.0f) ratio = 0.0f;
                    if (ratio > 1.0f) ratio = 1.0f;

                    // (A) 震動馬達：純連續線性漸強 (550 ~ 999)，進入 80cm 內穩定帶動馬達
                    uint16_t pwm_duty = (uint16_t)(550.0f + ratio * 449.0f);
                    Vibration_SetDuty(pwm_duty);

                    // (B) 蜂鳴器：30 cm 以內才開始叫（30 ~ 80 cm 之間保持安靜只震動）
                    if (g_distance_cm <= 30.0f) {
                        uint32_t half_period_ms;
                        uint32_t tone_hz;

                        if (g_distance_cm > 15.0f) {
                            half_period_ms = 160;
                            tone_hz        = 950;
                        } else {
                            half_period_ms = 70;
                            tone_hz        = 1150;
                        }

                        if (now - last_beep_tick >= half_period_ms) {
                            last_beep_tick = now;
                            beep_state = !beep_state;
                            if (beep_state) {
                                Buzzer_SetTone(tone_hz);
                            } else {
                                Buzzer_Stop();
                            }
                        }
                    } else {
                        // 30 ~ 80 cm：只關閉蜂鳴器，不要關震動馬達！
                        beep_state = 0;
                        Buzzer_Stop();
                    }
                }
                else {
                    // 未配戴 (Wear:0) 或距離 > 80 cm：徹底關閉震動與蜂鳴器
                    beep_state = 0;
                    Vibration_SetDuty(0);
                    Buzzer_Stop();
                }

    // 7. 每 500ms 傳送即時狀態至電腦終端機並更新 OLED 螢幕
        if (now - last_print_tick >= 500) {
            last_print_tick = now;
            char status_msg[128];
            snprintf(status_msg, sizeof(status_msg),
                     "Wear:%d (ADC:%4u) | Dist:%5.1fcm | Tilt:%4.1fdeg | Fall:%d SOS:%d\r\n",
                     g_is_wearing, g_fsr_filtered, g_distance_cm,
                     g_tilt_angle_deg, g_fall_detected, g_sos_triggered);
            UART_Print(status_msg);

            // 更新 OLED 螢幕顯示
            char oled_buf[32];
            ssd1306_Fill(Black);

            ssd1306_SetCursor(0, 0);
            snprintf(oled_buf, sizeof(oled_buf), "Wear:%d ADC:%4u", g_is_wearing, g_fsr_filtered);
            ssd1306_WriteString(oled_buf, Font_7x10, White);

            ssd1306_SetCursor(0, 16);
            snprintf(oled_buf, sizeof(oled_buf), "Dist: %5.1f cm", g_distance_cm);
            ssd1306_WriteString(oled_buf, Font_7x10, White);

            ssd1306_SetCursor(0, 32);
            snprintf(oled_buf, sizeof(oled_buf), "Tilt: %4.1f deg", g_tilt_angle_deg);
            ssd1306_WriteString(oled_buf, Font_7x10, White);

            ssd1306_SetCursor(0, 48);
            snprintf(oled_buf, sizeof(oled_buf), "Fall:%d  SOS:%d", g_fall_detected, g_sos_triggered);
            ssd1306_WriteString(oled_buf, Font_7x10, White);

            ssd1306_UpdateScreen();
    }

    HAL_Delay(20);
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
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.GainCompensation = 0;
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.ContinuousConvMode = ENABLE;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.DMAContinuousRequests = ENABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.OversamplingMode = DISABLE;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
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
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief FMAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_FMAC_Init(void)
{

  /* USER CODE BEGIN FMAC_Init 0 */

  /* USER CODE END FMAC_Init 0 */

  /* USER CODE BEGIN FMAC_Init 1 */

  /* USER CODE END FMAC_Init 1 */
  hfmac.Instance = FMAC;
  if (HAL_FMAC_Init(&hfmac) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FMAC_Init 2 */

  /* USER CODE END FMAC_Init 2 */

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
  hi2c1.Init.Timing = 0x40B285C2;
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
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 169;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 169;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 30;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 16999;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 4999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 TRIG_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_5|TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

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
