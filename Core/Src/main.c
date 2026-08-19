/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stdio.h"
#include "math.h"
#include "lcd.h"
#define PI 3.141592653
#define PWM_MIN  1000
#define PWM_MAX  2000
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WHO_AM_I_REG 0x75
#define MPU6050_ADDR 0xD0
#define GYRO_CONFIG_REG 0x1B
#define ACCEL_CONFIG_REG 0x1C
#define ACCEL_XOUT_H_REG 0x3B
#define TEMP_OUT_H_REG 0x41
#define GYRO_X_OUT_H_REG 0x43
#define PWR_MGMT_1_REG 0x6B
#define SMPLRT_DIV_REG 0x19
#define bool int
#define false 0
#define true 1


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
 I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

SRAM_HandleTypeDef hsram1;

/* USER CODE BEGIN PV */
int16_t Accel_X_RAW, Accel_Y_RAW, Accel_Z_RAW;
float Ax, Ay, Az;
int16_t Gyro_X_RAW, Gyro_Y_RAW, Gyro_Z_RAW;
float Gx, Gy, Gz;
float gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0;
uint8_t gyro_calibrated = 0;


typedef struct{
	float angle;
	float bias;
	float P[2][2];
	float Q_angle;
	float Q_bias;
	float R_measure;
} Kalman_t;

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_error;
    float output;
    float integral_limit;
    float output_limit;
} PID_Controller;

typedef enum {
	STOP,
	FORWARD,
	BACKWARD,
	LEFT,
	RIGHT,
	UP,
	DOWN,
	ROTATE_LEFT,
	ROTATE_RIGHT,
	AUTO
} DroneState;

float pitch = 0, roll = 0, yaw = 0;
uint32_t last_time = 0;
Kalman_t kalman_pitch, kalman_roll;
uint8_t rx_buffer[2];
uint8_t received_char = 0;
uint8_t new_data = 0;

PID_Controller pid_roll = {0};
PID_Controller pid_pitch = {0};
PID_Controller pid_yaw = {0};

float target_roll = 0.0f;
float target_pitch = 0.0f;
float target_yaw = 0.0f;

uint16_t base_throttle = 1000;
bool enable = true;


volatile DroneState current_state = STOP;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_FSMC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Kalman_Init(Kalman_t *kalman) {
    kalman->angle = 0;
    kalman->bias = 0;
    kalman->P[0][0] = 0;
    kalman->P[0][1] = 0;
    kalman->P[1][0] = 0;
    kalman->P[1][1] = 0;
    kalman->Q_angle = 0.001f;
    kalman->Q_bias = 0.003f;
    kalman->R_measure = 0.5f;
}




void PID_Init(PID_Controller* pid, float kp, float ki, float kd, float integral_limit, float output_limit) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
}

void PID_Init_All(void) {
    PID_Init(&pid_roll,  15.0f, 0.18f, 0.15f, 80.0f, 300.0f);
    PID_Init(&pid_pitch, 15.0f, 0.18f, 0.15f, 80.0f, 300.0f);
    PID_Init(&pid_yaw,   6.0f, 0.05f, 0.05f, 30.0f, 200.0f);
}

float PID_Update(PID_Controller* pid, float error, float dt) {

    float proportional = pid->Kp * error;


    pid->integral += error * dt;
    if(pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
    if(pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    float integral = pid->Ki * pid->integral;


    float derivative = pid->Kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;


    pid->output = proportional + integral + derivative;

    if(pid->output > pid->output_limit) pid->output = pid->output_limit;
    if(pid->output < -pid->output_limit) pid->output = -pid->output_limit;

    return pid->output;
}

float Kalman_Update(Kalman_t *kalman, float new_angle, float new_rate, float dt) {

    kalman->angle += dt * (new_rate - kalman->bias);
    kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0] + kalman->Q_angle);
    kalman->P[0][1] -= dt * kalman->P[1][1];
    kalman->P[1][0] -= dt * kalman->P[1][1];
    kalman->P[1][1] += kalman->Q_bias * dt;


    float y = new_angle - kalman->angle;
    float S = kalman->P[0][0] + kalman->R_measure;
    float K[2];
    K[0] = kalman->P[0][0] / S;
    K[1] = kalman->P[1][0] / S;


    kalman->angle += K[0] * y;
    kalman->bias += K[1] * y;


    float P00_temp = kalman->P[0][0];
    float P01_temp = kalman->P[0][1];

    kalman->P[0][0] -= K[0] * P00_temp;
    kalman->P[0][1] -= K[0] * P01_temp;
    kalman->P[1][0] -= K[1] * P00_temp;
    kalman->P[1][1] -= K[1] * P01_temp;

    return kalman->angle;
}

void Calculate_Attitude(void) {
    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - last_time) / 1000.0f;
    last_time = current_time;

    if(dt <= 0 || dt > 0.1f) {
        dt = 0.008f;
    }


    if (isnan(Ax) || isnan(Ay) || isnan(Az) || isnan(Gx) || isnan(Gy) || isnan(Gz)) {
        return;
    }


    if(fabs(Ax) > 4.0f || fabs(Ay) > 4.0f || fabs(Az) > 4.0f) {
        return;
    }

    if(fabs(Gx) > 500.0f || fabs(Gy) > 500.0f || fabs(Gz) > 500.0f) {
        return;
    }

    float accel_pitch = atan2(Ay, sqrt(Ax*Ax + Az*Az)) * 180.0f / PI;
    float accel_roll = atan2(-Ax, sqrt(Ay*Ay + Az*Az)) * 180.0f / PI;

    pitch = Kalman_Update(&kalman_pitch, accel_pitch, Gx, dt);
    roll = Kalman_Update(&kalman_roll, accel_roll, Gy, dt);
    yaw += Gz * dt;


    if(pitch > 180.0f) pitch -= 360.0f;
    else if(pitch < -180.0f) pitch += 360.0f;

    if(roll > 180.0f) roll -= 360.0f;
    else if(roll < -180.0f) roll += 360.0f;

    if(yaw > 180.0f) yaw -= 360.0f;
    else if(yaw < -180.0f) yaw += 360.0f;
}

void MPU6050_Init (void)
{
	uint8_t check, Data;
	HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, WHO_AM_I_REG,1, &check, 1, 1000);

	if(check == 104)
	{
		Data = 0;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, PWR_MGMT_1_REG,1 , &Data, 1, 1000);

		Data = 0x07;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &Data, 1, 1000);

		Data = 0x10;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &Data, 1, 1000);

		Data = 0x08;
		HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &Data, 1, 1000);
	}


}

uint8_t MPU6050_Read_Accel (void)
{
	uint8_t Rec_Data[6];

	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 6, 1000);
	if(status == HAL_OK){
		Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
		Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
		Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);

		Ax = Accel_X_RAW / 8192.0;
		Ay = Accel_Y_RAW / 8192.0;
		Az = Accel_Z_RAW / 8192.0;
		return 1;
	}
	else return 0;

}

uint8_t MPU6050_Read_Gyro(void)
{
    uint8_t Rec_Data[6];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, GYRO_X_OUT_H_REG, 1, Rec_Data, 6, 1000);
    if(status == HAL_OK){
        Gyro_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
        Gyro_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
        Gyro_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);

        Gx = Gyro_X_RAW / 32.8;
        Gy = Gyro_Y_RAW / 32.8;
        Gz = Gyro_Z_RAW / 32.8;


        if(gyro_calibrated) {
            Gx -= gyro_bias_x;
            Gy -= gyro_bias_y;
            Gz -= gyro_bias_z;
        }

        return 1;
    }
    else return 0;
}

void Set_Motor_PWM(uint8_t motor_num, uint16_t pulse_width){
	if (pulse_width < 1000) pulse_width = 1000;
	if (pulse_width > 2000) pulse_width = 2000;
	if(motor_num == 1){
	    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_width);
	}
	else if(motor_num == 2){
	    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse_width);
	}
	else if(motor_num == 3){
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse_width+120);
	}
	else if(motor_num == 4){
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pulse_width+120);
	}

}

void TEST_MOTOR(void){
    for(int i = 0; i <= 400; i += 100){
        uint16_t throttle = PWM_MIN + i;

        Set_Motor_PWM(1, throttle);
        Set_Motor_PWM(2, throttle);
        Set_Motor_PWM(3, throttle);
        Set_Motor_PWM(4, throttle);

        HAL_Delay(1000);
    }

    HAL_Delay(3000);
    for(int i = 400; i >= 0; i -= 100){
        uint16_t throttle = PWM_MIN + i;

        Set_Motor_PWM(1, throttle);
        Set_Motor_PWM(2, throttle);
        Set_Motor_PWM(3, throttle);
        Set_Motor_PWM(4, throttle);
        HAL_Delay(1000);
    }

}
void Apply_PID_To_Motors(float roll_output, float pitch_output, float yaw_output) {

	uint16_t motor1 = base_throttle + pitch_output + roll_output - yaw_output;
	uint16_t motor2 = base_throttle + pitch_output - roll_output + yaw_output;
	uint16_t motor3 = base_throttle - pitch_output + roll_output + yaw_output;
	uint16_t motor4 = base_throttle - pitch_output - roll_output - yaw_output;

    motor1 = (motor1 < PWM_MIN) ? PWM_MIN : (motor1 > PWM_MAX) ? PWM_MAX : motor1;
    motor2 = (motor2 < PWM_MIN) ? PWM_MIN : (motor2 > PWM_MAX) ? PWM_MAX : motor2;
    motor3 = (motor3 < PWM_MIN) ? PWM_MIN : (motor3 > PWM_MAX) ? PWM_MAX : motor3;
    motor4 = (motor4 < PWM_MIN) ? PWM_MIN : (motor4 > PWM_MAX) ? PWM_MAX : motor4;

    Set_Motor_PWM(1, motor1);
    Set_Motor_PWM(2, motor2);
    Set_Motor_PWM(3, motor3);
    Set_Motor_PWM(4, motor4);
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    received_char = rx_buffer[0];
    new_data = 1;
  }
}

void process_command(uint8_t cmd)
{
  switch (cmd)
  {
    case 'F':
      current_state =FORWARD;

      break;
    case 'B':
      current_state = BACKWARD;

      break;
    case 'L':
      current_state = LEFT;

      break;
    case 'R':
      current_state = RIGHT;

      break;
    case 'U':
      current_state = UP;
      break;
    case 'D':
      current_state = DOWN;
      break;
    case 'S':
      current_state = STOP;
      break;
    case 'Z':
      current_state = ROTATE_LEFT;
      break;
    case 'C':
      current_state = ROTATE_RIGHT;
      break;
    case 'A':
    	current_state = AUTO;
    default:

      break;
  }
}

void execute_drone_movement(void)
  {
      switch (current_state)
      {
        case STOP:
            target_pitch = 0;
            target_roll = 0;
            target_yaw = yaw;
        	break;

        case FORWARD:
        	target_pitch = 8.0f;
            target_roll = 0;
            target_yaw = yaw;
        	break;

        case BACKWARD:
        	target_pitch = -8.0f;
            target_roll = 0;
            target_yaw = yaw;
        	break;

        case LEFT:
        	target_roll = -8.0f;
            target_pitch = 0;
            target_yaw = yaw;
        	break;

        case RIGHT:
        	target_roll = 8.0f;
            target_pitch = 0;
            target_yaw = yaw;
        	break;

        case UP:
            if(base_throttle < 1650) {
                base_throttle += 10;
            }
            target_pitch = 0;
            target_roll = 0;
            target_yaw = yaw;
        	break;

        case DOWN:
            if(base_throttle > 1150) {
                base_throttle -= 2;
            }
            target_pitch = 0;
            target_roll = 0;
        	break;

        case ROTATE_LEFT:
            target_yaw = yaw - 45.0f;
            if(target_yaw < -180.0f) target_yaw += 360.0f;
            target_pitch = 0;
            target_roll = 0;
        	break;

        case ROTATE_RIGHT:
            target_yaw = yaw + 45.0f;
            if(target_yaw > 180.0f) target_yaw -= 360.0f;
            target_pitch = 0;
            target_roll = 0;
        	break;

        case AUTO:
        	base_throttle = 1000;
        	enable = false;
        	break;
      }
  }


void Gyro_Calibration(void) {
    uint16_t samples = 500;
    float gx_sum = 0, gy_sum = 0, gz_sum = 0;


    for(uint16_t i = 0; i < samples; i++) {
        if(MPU6050_Read_Gyro()) {
            gx_sum += Gx;
            gy_sum += Gy;
            gz_sum += Gz;
        }
        HAL_Delay(5);
    }

    gyro_bias_x = gx_sum / samples;
    gyro_bias_y = gy_sum / samples;
    gyro_bias_z = gz_sum / samples;

    gyro_calibrated = 1;


    HAL_Delay(2000);
}

void Calculate_Attitude_And_PID(void) {
    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - last_time) / 1000.0f;
    last_time = current_time;

    if(dt <= 0 || dt > 0.1f) {
        dt = 0.008f;
    }


    if(!MPU6050_Read_Accel() || !MPU6050_Read_Gyro()) {
        return;
    }


    float accel_pitch = atan2(Ay, sqrt(Ax*Ax + Az*Az)) * 180.0f / PI;
    float accel_roll = atan2(-Ax, sqrt(Ay*Ay + Az*Az)) * 180.0f / PI;

    pitch = Kalman_Update(&kalman_pitch, accel_pitch, Gx, dt);
    roll = Kalman_Update(&kalman_roll, accel_roll, Gy, dt);
    yaw += Gz * dt;


    if(pitch > 180.0f) pitch -= 360.0f;
    else if(pitch < -180.0f) pitch += 360.0f;
    if(roll > 180.0f) roll -= 360.0f;
    else if(roll < -180.0f) roll += 360.0f;
    if(yaw > 180.0f) yaw -= 360.0f;
    else if(yaw < -180.0f) yaw += 360.0f;


    float roll_error = target_roll - roll;
    float pitch_error = target_pitch - pitch;
    float yaw_error = target_yaw - yaw;

    float roll_output = PID_Update(&pid_roll, roll_error, dt);
    float pitch_output = PID_Update(&pid_pitch, pitch_error, dt);
    float yaw_output = PID_Update(&pid_yaw, yaw_error, dt);


    Apply_PID_To_Motors(roll_output, pitch_output, yaw_output);
}

void Safe_Motor_Start(void){
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_Delay(200);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, PWM_MIN);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWM_MIN);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, PWM_MIN);
    HAL_Delay(2000);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_Delay(6000);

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
  MX_I2C2_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_FSMC_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart2, rx_buffer, 1);
  LCD_INIT();
  MPU6050_Init();
  PID_Init_All();
  HAL_Delay(3000);
  Gyro_Calibration();
  Safe_Motor_Start();
  HAL_Delay(100);
  HAL_Delay(2000);
  LCD_DrawString(30,40,"Pitch: ");
  LCD_DrawString(30,60,"Roll:  ");
  LCD_DrawString(30,80,"Yaw:   ");
  LCD_DrawString(30,100,"Gyro X: ");
  LCD_DrawString(30,120,"Gyro Y: ");
  LCD_DrawString(30,140,"Accel Z: ");

  //char buffer[20];
  Kalman_Init(&kalman_pitch);
  Kalman_Init(&kalman_roll);
  last_time = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if(enable == true){
	    if (new_data)
	    {
	      process_command(received_char);
	      new_data = 0;


	      HAL_UART_Receive_IT(&huart2, rx_buffer, 1);
	    }



	    execute_drone_movement();

	    Calculate_Attitude_And_PID();



	    uint8_t accel_ok = MPU6050_Read_Accel();
	    uint8_t gyro_ok = MPU6050_Read_Gyro();

	    //if(accel_ok && gyro_ok) {
		//	sprintf(buffer, "%.1f    ", pitch);
		//	LCD_DrawString(80, 40, buffer);

		//	sprintf(buffer, "%.1f    ", roll);
		//	LCD_DrawString(80, 60, buffer);

		//	sprintf(buffer, "%.1f    ", yaw);
		//	LCD_DrawString(80, 80, buffer);


		//	sprintf(buffer, "%.1f    ", Gx);
		//	LCD_DrawString(80, 100, buffer);

		//	sprintf(buffer, "%.1f    ", Gy);
		//	LCD_DrawString(80, 120, buffer);

		//	sprintf(buffer, "%.2f    ", Az);
		//	LCD_DrawString(80, 140, buffer);

	  }
	  else {
		  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1000);
		  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1000);
		  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
		  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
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

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 72-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 72-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 20000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 72-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 20000-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pin : PD12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PE1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

}

/* FSMC initialization function */
static void MX_FSMC_Init(void)
{

  /* USER CODE BEGIN FSMC_Init 0 */

  /* USER CODE END FSMC_Init 0 */

  FSMC_NORSRAM_TimingTypeDef Timing = {0};

  /* USER CODE BEGIN FSMC_Init 1 */

  /* USER CODE END FSMC_Init 1 */

  /** Perform the SRAM1 memory initialization sequence
  */
  hsram1.Instance = FSMC_NORSRAM_DEVICE;
  hsram1.Extended = FSMC_NORSRAM_EXTENDED_DEVICE;
  /* hsram1.Init */
  hsram1.Init.NSBank = FSMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux = FSMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType = FSMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth = FSMC_NORSRAM_MEM_BUS_WIDTH_16;
  hsram1.Init.BurstAccessMode = FSMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalPolarity = FSMC_WAIT_SIGNAL_POLARITY_LOW;
  hsram1.Init.WrapMode = FSMC_WRAP_MODE_DISABLE;
  hsram1.Init.WaitSignalActive = FSMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation = FSMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal = FSMC_WAIT_SIGNAL_DISABLE;
  hsram1.Init.ExtendedMode = FSMC_EXTENDED_MODE_DISABLE;
  hsram1.Init.AsynchronousWait = FSMC_ASYNCHRONOUS_WAIT_DISABLE;
  hsram1.Init.WriteBurst = FSMC_WRITE_BURST_DISABLE;
  /* Timing */
  Timing.AddressSetupTime = 15;
  Timing.AddressHoldTime = 15;
  Timing.DataSetupTime = 255;
  Timing.BusTurnAroundDuration = 15;
  Timing.CLKDivision = 16;
  Timing.DataLatency = 17;
  Timing.AccessMode = FSMC_ACCESS_MODE_A;
  /* ExtTiming */

  if (HAL_SRAM_Init(&hsram1, &Timing, NULL) != HAL_OK)
  {
    Error_Handler( );
  }

  /** Disconnect NADV
  */

  __HAL_AFIO_FSMCNADV_DISCONNECTED();

  /* USER CODE BEGIN FSMC_Init 2 */

  /* USER CODE END FSMC_Init 2 */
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
