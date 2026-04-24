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
#include "cmsis_os.h"
#include "adc.h"
#include "can.h"
#include "crc.h"
#include "dac.h"
#include "dma.h"
#include "i2c.h"
#include "rng.h"
#include "rtc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "stdbool.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "robot.h"
#include "bsp_log.h"
#include "bsp_init.h"
#include "dji_motor.h"
#include "daemon.h"
#include "serial_cboard_stm/serial_cboard_stm.h"
#include "ins_task.h"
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
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
    double speedi = 0;
static DJIMotorInstance *djimotor; // left right forward back
static DJIMotorInstance *yawmotor; // left right forward back

static float yawangle = 0;
static uint8_t chassis_reset_in_progress = 1;
static Closeloop_Type_e chassis_saved_outer_loop;

/* USART6 instance for simple HI/hello test */
/* serial_cboard_stm module will register USART6 and handle frames */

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
    MX_CAN1_Init();
    MX_CAN2_Init();
    MX_SPI1_Init();
    MX_TIM4_Init();
    MX_TIM5_Init();
    MX_USART3_UART_Init();
    MX_RNG_Init();
    MX_RTC_Init();
    MX_TIM1_Init();
    MX_TIM10_Init();
    MX_USART1_UART_Init();
    MX_USART6_UART_Init();
    MX_TIM8_Init();
    MX_I2C2_Init();
    MX_I2C3_Init();
    MX_SPI2_Init();
    MX_CRC_Init();
    MX_DAC_Init();
    /* USER CODE BEGIN 2 */
    // RobotInit(); // 唯一的初始化函数
    HAL_Delay(2000);
    BSPInit();
Motor_Init_Config_s chassis_motor_config = {
    .can_init_config = {
        .can_handle = &hcan1,
        .tx_id = 1,
    },

    .controller_param_init_config = {
        .angle_PID = {
            .Kp = 2.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .CoefA = 0.5f,
            .CoefB = 0.6f,
            .DeadBand = 0.5f,
            .Output_LPF_RC = 0.02f,
            .Improve =
                PID_Trapezoid_Intergral |
                PID_ChangingIntegrationRate |
                PID_Integral_Limit |
                PID_OutputFilter |
                PID_DerivativeFilter,
            .IntegralLimit = 0.5f,
            .MaxOut = 8191L * 200,
        },
        .speed_PID = {
            .Kp = 2.0f,
            .Ki = 0.0f,
            .Kd = 0.1f,
            .IntegralLimit = 3000,
            .Output_LPF_RC = 0.03f,
            .Improve =
                PID_Trapezoid_Intergral |
                PID_Integral_Limit |
                PID_Derivative_On_Measurement |
                PID_OutputFilter,
            .MaxOut = 13000,
        },
    },

    .controller_setting_init_config = {
        .angle_feedback_source = MOTOR_FEED,
        .speed_feedback_source = MOTOR_FEED,
        .outer_loop_type = ANGLE_LOOP,
        .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
    },

    .motor_type = M3508,
};

    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id =1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp =40,//0.4_0.25(2_28)i
                .Ki = 0,//0.15
                .Kd = 0.002,//0.006
                .CoefA = 0.5,//0.5
                .CoefB = 0.6,//0.6
                .DeadBand = 0.02,//0.005
                .Output_LPF_RC = 0.01,//0.01
                .Improve = PID_Trapezoid_Intergral |PID_ChangingIntegrationRate| PID_Integral_Limit| PID_OutputFilter|PID_DerivativeFilter,
                .IntegralLimit =0.5,//1
                .MaxOut = 800,//600
            },
            .speed_PID = {
                .Kp=600,//14000_10000(2_28)
                .Ki = 0,//纯P
                .Kd =0,//0.0005
                // .CoefA =1500,//1500
                // .CoefB =2000,//2000
                .Output_LPF_RC = 0.02,//0.005
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit  | PID_OutputFilter,
                .IntegralLimit =5000,//3000
                .MaxOut = 20000,//20000
            },
            .current_PID = {
                .Kp = 1,
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 15000,
            }
        },
        .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                // For GM6020 (yaw) prefer speed outer loop so slider controls RPM directly
                .outer_loop_type = SPEED_LOOP,
                .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            },
        .motor_type = GM6020};

    djimotor = DJIMotorInit(&chassis_motor_config);
    yawmotor = DJIMotorInit(&yaw_config);

    LOGINFO("[main] SystemInit() and RobotInit() done");

    /* register motors with serial_cboard_stm to allow serial->motor control mapping */
    /* Order: yaw (GM6020) first -> mapped to serial id 1; chassis (M3508) second -> mapped to serial id 2 */
    serial_cboard_register_motors(yawmotor, djimotor);
    /* motors are allowed to be enabled — soft enable/disable removed (see serial_cboard_stm) */

    /* initialize serial cboard STM side (registers USART6, starts tick tasks) */
    serial_cboard_init();
    // disable applying serial commands during startup reset
    serial_cboard_set_accept_commands(0);
    // Save chassis current outer loop mode and change to speed loop to emulate yaw's constant speed behavior
    if (djimotor) {
        chassis_saved_outer_loop = djimotor->motor_settings.outer_loop_type;
        DJIMotorOuterLoop(djimotor, SPEED_LOOP);
        DJIMotorEnable(djimotor); // ensure chassis motor enabled
    }
    // disable applying serial commands during startup reset
    serial_cboard_set_accept_commands(0);
    /* USER CODE END 2 */

    /* Call init function for freertos objects (in freertos.c) */
    // MX_FREERTOS_Init();

    /* Start scheduler */
    // osKernelStart();

    /* We should never get here as control is now taken by the scheduler */
    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        // Remote control removed: main loop sets motor refs directly by default.
        /* drive the serial cboard periodic sender */
        serial_cboard_tick();
        DaemonTask();
        // During startup reset apply a fixed reverse speed ref (matching yaw's speed-loop behavior), and wait until chassis current > threshold
        if (chassis_reset_in_progress) {
            // apply constant reverse speed -5 (units: deg/s or appropriate ref interpreted by DJIMotorSetRef)
            DJIMotorSetRef(djimotor, -20.0f);
            // check for impact current (exceeding threshold)
            if (djimotor && ((int)djimotor->measure.real_current > 7000 || (int)djimotor->measure.real_current < -7000)) {
                // compute raw total angle
                float raw_total_angle = djimotor->measure.total_round * 360.0f + djimotor->measure.angle_single_round;
                // set software zero offset to current raw angle so reported and control total_angle become zero
                djimotor->measure.total_angle_offset = raw_total_angle;
                // set displayed total angle to 0 for immediate effect
                djimotor->measure.total_angle = 0.0f;
                // restore chassis outer loop to its previous type and re-enable serial command application
                DJIMotorOuterLoop(djimotor, chassis_saved_outer_loop);
                // ensure motor is enabled after reset
                DJIMotorEnable(djimotor);
                // re-enable auto direction flip for chassis now that reset finished
                djimotor->auto_dir_flip_enabled = 1;
                // re-enable serial command application
                serial_cboard_set_accept_commands(1);
                // clear desired ref and stop outputs to avoid continuing reverse drive
                DJIMotorSetRef(djimotor, 0.0f);
                if (djimotor) {
                    djimotor->speed_dir = 1;
                    djimotor->motor_controller.pid_ref = 0.0f; // immediate stop of output
                }
                chassis_reset_in_progress = 0;
            }
        }
        DJIMotorControl();
        // If serial actuation is active then the serial module will set the refs
        HAL_Delay(2);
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
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 6;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM14 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* USER CODE BEGIN Callback 0 */

    /* USER CODE END Callback 0 */
    if (htim->Instance == TIM14)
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
