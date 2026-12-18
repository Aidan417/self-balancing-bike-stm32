/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "stm32f4xx_it.h"
#include "ch_serial.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Frame length sent by the vision board over USART2. Only bytes 0 (reverse flag)
 * and 1 (steering angle) are used; the buffer must still hold the full frame,
 * because HAL writes VISION_FRAME_LEN bytes into it. */
#define VISION_FRAME_LEN   8
/* Servo PWM counts per degree of steering. The original code wrote 65/9, which is
 * integer division in C and evaluates to 7; 7 is the value the bike was tuned with,
 * so it is kept explicitly. */
#define SERVO_PWM_PER_DEG  7
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
float low_pass_filter2(float value);
PID_new Angle_PID, Ang_Vel_PID,MOTOR1_PID;
extern uint8_t pData;
extern uint8_t pData1;
extern uint8_t delivery_data[VISION_FRAME_LEN];
static raw_t raw = {0};             /* IMU stram read/control struct */
static uint8_t decode_succ;
uint8_t Speed_Flag;      //电机速度环
uint8_t CH100_Flag;     //读陀螺仪
uint8_t Balance_Flag_2;  //角速度
uint8_t Circle_Flag;    //角加速度
uint8_t i;
uint8_t ch;
float pitch;//倾斜度
float Tar_Ang_Vel_Y;
float Target_Angle_Y;
int16 Speed_Now;
int16 Max_Speed = 2500;

float Speed_control;
float Zero_Angle = -1.26;  
int aflag = 0;
int dflag = 0;


 
int16 Target_Speed=0;
int16 servopwm_mid = 1529;//舵机中值pwm
int Angel=0;//传输的角度值
int16 servopwm = 1529;//当前舵机pwm

int16 Back_speed = 599;//后轮速度
int Flag_Back_speed=0;//后轮标志位

int16 GYRO_Real_Y;//角速度
int16 Last_GYRO_Real_Y;
float Theory_Duty;

float turn_change = 0;
float turn_change_kp=0;

float run_change = 0;
float run_servo_kp=0.00267;
float run_motor_kp=0;



//float MOTOR1[4]  = { 0.00, 0.00000, 0.0, 1000};
float MOTOR1[4]  = { -0.004, -0.000033, 0.0, 1000};
//float MOTOR1[4]  = { -0.004 , -0.000055, 0.0, 1000};
//float Angle[4]   = { 9.0, 0,   29,   500};
float Ang_Vel[4] = { -65.0, -0.05, 0,   500};	
float Angle[4]   = {8.8, 0, 11.8, 500};
//float Ang_Vel[4] = {-35.0, 0.05, 0, 500};	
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
  MX_TIM3_Init();
  MX_TIM13_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,GPIO_PIN_RESET);
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);			 //开启编码器模式 
  HAL_TIM_Base_Start_IT(&htim4);                  		 //开启编码器的中断
  HAL_TIM_Base_Start_IT(&htim3); 
  HAL_TIM_Base_Start_IT(&htim13);											 //开启定时器的中断
	HAL_UART_Receive_IT( &huart3, &pData, 1);
	HAL_UART_Receive_IT( &huart2, &pData1, 1);
	HAL_TIM_Base_Start_IT(&htim1);
	void low_pass_filter_init(void);
	low_pass_filter_init();
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim13, TIM_CHANNEL_1);
 	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 499);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 499);
	__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, 1529);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

#ifdef __GNUC__
  /* With GCC/RAISONANCE, small printf (option LD Linker->Libraries->Small printf
     set to 'Yes') calls __io_putchar() */
  #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */
/**
  * @brief  Retargets the C library printf function to the USART.
  * @param  None
  * @retval None
  */
PUTCHAR_PROTOTYPE
{
  /* Place your implementation of fputc here */
  /* e.g. write a character to the EVAL_COM1 and Loop until the end of transmission */
	HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

uint8_t pData = 0;
uint8_t pData1 = 0;
uint8_t delivery_data[VISION_FRAME_LEN] = {0};
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if( huart == &huart3 )
	{
		HAL_UART_Receive_IT(&huart3, &pData, 1);		
		ch = pData;
		decode_succ = ch_serial_input(&raw,ch);	
		pitch = raw.imu[0].eul[1];
		pitch = low_pass_filter2(pitch);
	}
	
	if( huart == &huart2)
	{
		/* Copy the fields out first, then re-arm reception into the same buffer. */
		Angel = delivery_data[1];
		Flag_Back_speed = delivery_data[0];
		HAL_UART_Receive_IT(&huart2, delivery_data, VISION_FRAME_LEN);
		if(Angel>127)Angel = Angel-255;
		servopwm = servopwm_mid - (int16)(SERVO_PWM_PER_DEG * Angel);   
		__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, servopwm);
		if(Flag_Back_speed)
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Back_speed);
 
		if(!Flag_Back_speed)
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 499);//接收工控机指令
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	// if(0)
	
  if(htim->Instance == htim1.Instance)
  {
			i++;
			if(Speed_Now>Max_Speed||Speed_Now<-Max_Speed)   //转速过快保护
				{
					while(1)
					{ 
						__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 499);
					}
		    }
		if(i==76)
		{
		  Speed_Flag = 1;
			i=0;
		}
		if(i%11==0)
		{
		  Balance_Flag_2=1;
		}
		if(i%17==0)																			//读取编码器
		{	  
			int16 zj;	
			zj = __HAL_TIM_GetCounter(&htim4);							//获取计数值
			__HAL_TIM_SetCounter(&htim4, 0);								//清空计数值
			if(zj>=5000)
				{
					zj=zj-10000;
				}
      Speed_Now = zj;
			//printf("%d\r\n", zj);//输出转速			
    }
//			if(CH100_Flag)
//			{
//			Last_GYRO_Real_Y=GYRO_Real_Y;
//			GYRO_Real_Y=(int16)(-((float)raw.imu[0].gyr[1]+4)/16.4f);
//		  GYRO_Real_Y=GYRO_Real_Y*0.7f+Last_GYRO_Real_Y*0.3f;			
//			}
		if(Speed_Flag)//速度环
		{
			Speed_Flag=0;
			Speed_control = PID_Realize(&MOTOR1_PID, MOTOR1, Speed_Now, Target_Speed);			
		  //printf("%f  %d   	\r\n",Speed_control,Speed_Now);			
			//Speed_control = range_protect(Speed_control, -200, 200);		
			Target_Angle_Y = Speed_control+Zero_Angle;
		}     	
		if(Balance_Flag_2)//角度环
		{
			Balance_Flag_2=0;
			Tar_Ang_Vel_Y = PID_Realize(&Angle_PID, Angle,pitch ,Target_Angle_Y);
			//Tar_Ang_Vel_Y = range_protect(Tar_Ang_Vel_Y,-250,250);
			//Tar_Ang_Vel_Y=-Tar_Ang_Vel_Y;
		}		
	  if(i%3==0)//角速度环
		{
		Theory_Duty = PID_Realize(&Ang_Vel_PID, Ang_Vel,10*(raw.imu[0].gyr[0]),Tar_Ang_Vel_Y);
		//Theory_Duty = PID_Realize(&Ang_Vel_PID, Ang_Vel,10*(raw.imu[0].gyr[0]),0);			
			Theory_Duty = range_protect(Theory_Duty,-300,300);
			//printf("%f,%f\r\n",pitch,low_pass_filter2(pitch));	
								
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Theory_Duty+499);
			//printf("%f\r\n",Theory_Duty);
		}			
	}
			else if(htim->Instance == htim4.Instance)
		{
			
		}
	
}

float fc = 2.0f;     //????
float Ts = 0.01f;    //????
float pi = 3.14159f; //?
float alpha = 0.03f;     //????

/************************ ?????? alpha *****************************/
void low_pass_filter_init(void)
{
  float b = 2.0 * pi * fc * Ts;
  alpha = b / (b + 1);
}

float low_pass_filter2(float value)
{
  static float out_last = 0; //??????
  float out;

  /***************** ?????????? out_last ?? ******************/
  static char fisrt_flag = 1;
  if (fisrt_flag == 1)
  {
    fisrt_flag = 0;
    out_last = value;
  }

  /*************************** ???? *********************************/
  out = out_last + alpha * (value - out_last);
  out_last = out;

  return out;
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
