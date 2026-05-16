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
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Constants and configuration
#define DOF 6
#define MAX_TRAJ_POINTS 2000
#define PI 3.14159265358979323846f
#define DEG_TO_RAD (PI/180.0f)
#define RAD_TO_DEG (180.0f/PI)
#define PICK_ANGLE 	150 
#define PLACE_ANGLE 0
// B-spline trajectory planning
#define MAX_CONTROL_POINTS 100
#define B_SPLINE 1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
// C?u trúc cho spline interpolation
typedef struct {
    float *x, *y, *z;
    float *a, *b, *c, *d;  // Coefficients for cubic spline
    int n;
} CubicSpline;
// Robot parameters (DH parameters)
typedef struct {
    float a[DOF];  // Link lengths
    float d[DOF];  // Link offsets
    float alpha[DOF]; // Link twists
} RobotParams;
// C?u trúc d? luu thông tin qu? d?o m? r?ng
typedef struct {
    float pos[3];    // v? trí
    float vel[3];    // v?n t?c
    float acc[3];    // gia t?c
} TrajectoryPoint;
// Global robot parameters
static RobotParams robot_params = {
    .a = {0.22549999919434f, 0.22112379280356f, 0.11125112358983f, 0.11125112358983f, 0.19f} // joint 6 need to be adjusted
//    .d = {0.089159, 0.0, 0.0, 0.10915, 0.09465, 0.0823}
};

// Structure for 3D position
typedef struct {
    float x, y, z;
} Position3D;

typedef struct {
    Position3D control_points[MAX_CONTROL_POINTS];
    int num_points;
    int degree;  // B?c c?a B-spline (thu?ng là 3)
} BSpline;
// Structure for Euler angles
typedef struct {
    float roll, pitch, yaw;
} EulerAngles;

// Structure for joint angles
typedef struct {
    float q[DOF];
} JointAngles;
JointAngles q_ ;
// Structure for transformation matrix (4x4)
typedef struct {
    float m[4][4];
} Matrix4x4;

// Structure for trajectory parameters (quintic polynomial)
typedef struct {
    float a[DOF], b[DOF], c[DOF], d[DOF], e[DOF], f[DOF];
} TrajectoryParams;
typedef struct {
    float a[3], b[3], c[3], d[3], e[3], f[3];
} QuinticParams;
typedef enum {
	IDLE,RUNING,READY
}State_arm;
State_arm STATE = IDLE;
// Global variables (optimized for memory usage)
uint16_t c_pick =0;
char buffer[2000];
uint8_t start_flag = 0;
uint8_t rx_byte;
uint8_t done_flag = 0;
uint8_t path_index = 0;
uint32_t sizeflo = 0;
uint32_t sizestr = 0;
uint8_t path_size = 0;
volatile float x_pos = 0.33;
volatile float y_pos = 0.27;
volatile uint8_t detect_flag = 0;
volatile uint32_t last_interrupt_time = 0;
#define DEBOUNCE_TIME 2000  // 50ms
float path[100][3];
float qtraj[DOF][MAX_TRAJ_POINTS];
Position3D current_position={.x = 0, .y=0, .z = 0.855};
float current_angle[3];
float destination[3];
// TIME MANAGER
uint32_t start_time=0;
uint32_t time_wait =0;
const uint32_t time_out= 10000;

// lemon classification
volatile uint8_t class_id = 0; 
#define GOOD_LEMON 3
#define YELLOW_LEMON 4
#define BAD_LEMON 2
#define ON GPIO_PIN_RESET
#define OFF GPIO_PIN_SET
// Previous joint angles for trajectory continuity
static JointAngles prev_joint_angles = {0};
static int trajectory_initialized = 0;

// Motor control parameters
#define JOINT1 0
#define JOINT2 1
#define JOINT3 2
#define JOINT4 3
#define JOINT5 4
#define JOINT6 5
#define STEP_PER_ROUND (6400.f/360.f)
// Steps per unit (steps/mm for linear axes, steps/degree for rotary axes)
static float axis_steps_per_unit[DOF] = {
    (STEP_PER_ROUND*5.18f*8.3333f), //6.25f),   // X axis:steps/degree 
    (STEP_PER_ROUND*6.4166f), //4.8125f),   // Y axis: steps/degree 
    (STEP_PER_ROUND*13.7335f*5.0833f), //3.8125f),  // Z axis: steps/degree 
    STEP_PER_ROUND,  // A axis: steps/degree (360°/16 steps = 22.22)
    (STEP_PER_ROUND*3.75f), //2.8125f),  // B axis: steps/degree
    STEP_PER_ROUND   // C axis: steps/degree
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */
// Utility functions
void xyz_copy(Position3D *, float*);
float normalize_angle_rad(float angle) ;
float normalize_angle_deg(float angle) ;
float sign(float x) ;
float safe_acos(float x);
float safe_asin(float x);
int is_within_limits(float angle, float min_limit, float max_limit);
float atan2_with_min_rotation(float y, float x, float prev_angle) ;
void build_matrix(const Position3D* pos, const EulerAngles* euler, Matrix4x4* matrix) ;
void matrix_to_euler(const Matrix4x4* matrix, EulerAngles* euler);
void forward_kinematics_6dof(const JointAngles* q, Position3D* position, EulerAngles* euler) ;
int inverse_kinematics_6dof(const Position3D* position, const EulerAngles* euler, JointAngles* q) ;
void get_quintic_trajectory(const float* q0, const float* qT, float T, TrajectoryParams* params);
void get_quintic_trajectory2(const float* q0, const float* qT, float T, TrajectoryParams* params, uint8_t is_pos);
float evaluate_quintic_trajectory(const TrajectoryParams* params, float t, int dof);
void evaluate_quintic_trajectory2(const TrajectoryParams* params, float t, float* q, uint8_t is_pos);
int move_abs_j(const JointAngles* q0, const JointAngles* qT, float T, int* num_points);
int move_l(const JointAngles* q0, const Position3D* target_pos, const EulerAngles* target_euler, float T, int* num_points) ;
int move_j(const JointAngles* q0, const Position3D* target_pos, const EulerAngles* target_euler, float T, int* num_points) ;
void init_trajectory_system(void) ;
void update_previous_joint_angles(const JointAngles* q);
void joints_deg_to_rad(JointAngles* q);
void joints_rad_to_deg(JointAngles* q);
void init_move(void);
void final_move(void);

//=====================================================================================================================================
void calculate_via_velocities(float (*path)[3], int path_size, float* velocities, float max_vel);
void get_quintic_trajectory_with_vel(const float* q0, const float* qT, 
                                    const float* v0, const float* vT,
                                    float T, TrajectoryParams* params, uint8_t is_pos);
void FOLLOW_SMOOTH(void);
int move_l_smooth(const JointAngles* q0, const Position3D* target_pos, 
                 const EulerAngles* target_euler, const float* v_start, 
                 const float* v_end, float T, int* num_points);
float calculate_distance(const Position3D* p1, const Position3D* p2);
//=====================================================================================================================================
void calculate_knot_vector(int n, int p, float* knots);
// Basis function cho B-spline (Cox-de Boor recursion)
float basis_function(int i, int p, float t, float* knots);
// Tính di?m trên B-spline curve
Position3D evaluate_bspline(BSpline* spline, float t, float* knots) ;
// T?o B-spline t? path points
void create_bspline_from_path(float (*path)[3], int path_size, BSpline* spline);
// FOLLOW function s? d?ng B-spline
void FOLLOW_BSPLINE(void);								 
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // Enable DWT
    DWT->CYCCNT = 0;                                 // Reset counter
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;            // Enable CYCCNT
}
void usleep(uint32_t us) {
    uint32_t cycles = (SystemCoreClock / 1000000L) * us;
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles);
}
void msleep(uint32_t ms) {
    uint32_t delay = ms;
		while(delay--){
			usleep(1000);
		}
}

//======================================================================================
void get_quintic_trajectory_with_accel(float* s0, float* sT, float T, 
                                     float* v0, float* vT, 
                                     float* a0, float* aT, 
                                     QuinticParams* params) ;
void evaluate_quintic_trajectory_with_accel(QuinticParams* params, float t, float* result);
void calculate_direction(Position3D* p0, Position3D* pT, float* direction, float* distance);
int move_l_with_speed(const JointAngles* q0, const Position3D* target_pos, 
                     const EulerAngles* target_euler, float T, 
                     float speed_start, float speed_end, int* num_points);
void FOLLOW_ENHANCED(void);
										 
//======================================================================================
// Stub function for motor stepping 
void step_motor(int axis, int direction);
// 6-DOF synchronized Bresenham algorithm
void bresenham_6dof(const JointAngles* start, const JointAngles* end, float feedrate_units_per_min, float distance) ;
// Enhanced Bresenham for Cartesian coordinates (X, Y, Z + rotations)
void bresenham_6dof_cartesian(float x0, float y0, float z0, float rx0, float ry0, float rz0,
                             float x1, float y1, float z1, float rx1, float ry1, float rz1,
                             float feedrate_mm_per_min) ;
// Execute trajectory using Bresenham interpolation
void execute_trajectory_bresenham(int num_points, float feedrate_mm_per_min, float distance);		
//inline void setCurrent(float degree){// set only position value, not turn motor
//	current_Position = degree;
//	count = (int)(current_Position*(float)RATIO*(float)CPR/360);
//========================================> SPLINE <=========================================
void calculate_spline_coefficients(float* points, float* a, float* b, float* c, float* d, int n) ;
// Ðánh giá spline t?i di?m t
float evaluate_spline(float* a, float* b, float* c, float* d, int n, float t);
// Tính v?n t?c t? spline (d?o hàm b?c nh?t)
float evaluate_spline_velocity(float* b, float* c, float* d, int n, float t) ;
// Hàm tính d? dài cung (arc length) cho velocity planning
float calculate_arc_length(CubicSpline* spline, float t_start, float t_end, int segments);
// Hàm chính t?o qu? d?o mu?t
int generate_smooth_trajectory(float waypoints[][3], int num_waypoints, 
                              float feedrate_mm_per_min, float max_acceleration,
                              int output_segments);
// Hàm wrapper d? th?c thi qu? d?o mu?t
void execute_smooth_trajectory(float waypoints[][3], int num_waypoints, 
                              float feedrate_mm_per_min, float max_acceleration) ;
// Hàm ti?n ích d? t?o qu? d?o v?i t?c d? thích ?ng
void execute_adaptive_trajectory(float waypoints[][3], int num_waypoints, 
                                float base_feedrate, float corner_slowdown_factor) ;
//==========================================================================================
void stringToTable(char* str, int s, float* table){
		int pre =0, c = 0; // B? qua d?u '{'
		if(str[0] =='{') pre=1;
		for(int i = 0;i<s;i++){
			if(str[i]=='{'){
				pre=i+1;
			}
		}
    //int len = strlen(str) - 1;    // B? d?u '}'

    for (int i = pre; i < s; i++) {
        if (str[i] == ',' || str[i] == '}') {
            char temp[16] = {0}; // clear
            int idx = 0;
            for (int j = pre; j < i; j++) {
                temp[idx++] = str[j];
            }
            temp[idx] = '\0';
            table[c++] = atof(temp);
						//if(i==c_pick) c_pick=c; // --> fix later
						
						
//						#if CUSTOM_UART_INTERRUPT==0
//							if(c==1) sprintf(temp, "\n%.2f, ", table[c-1]);
//							else sprintf(temp, "%.2f, ", table[c-1]);
//							UART_SEND(1, temp);
//						#endif
            pre = i + 1;
        }
    }
    sizeflo = c;
}
void USART_sendByte(char c){
	while (!(USART1->SR & USART_SR_TXE));  // Wait until TXE (Transmit Data Register Empty)
	USART1->DR = (uint8_t)c;
}

void USART_SendString(USART_TypeDef *USARTx, char* data){
	while (*data){
		while (!(USARTx->SR & USART_SR_TXE)); // Wait until TXE
		USARTx->DR = *data++;
	}
}
inline void enable_stepper(void){
	HAL_GPIO_WritePin(GPIOB, enable_Pin, GPIO_PIN_RESET);
}
inline void disable_stepper(void){
	HAL_GPIO_WritePin(GPIOB, enable_Pin, GPIO_PIN_SET);
}

void FOLLOW(void);
// Hàm di?u khi?n servo
void servo_set_angle(float angle) {
    // Gi?i h?n góc t? 0 d?n 180 d?
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    
    // Chuy?n d?i góc sang pulse width
    // 0° = 1ms (100 counts), 90° = 1.5ms (150 counts), 180° = 2ms (200 counts)
    uint16_t pulse_width = (uint16_t)(100 + (angle / 180.0) * 100);
    
    // C?p nh?t Compare Register
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_width);
}
void lemon_detection(void){
	
	if(class_id == GOOD_LEMON){
		if ((float)current_position.z<0.75){
			float PATH[][3] ={{current_position.x,current_position.y, current_position.z} , {x_pos, y_pos, 0.047}, {x_pos, y_pos, 0.1}, {-0.23, 0.25, 0.12}};
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
		}
		else{
			float PATH[][3] ={{0.2225, 0.0, 0.24875}, {x_pos, y_pos, 0.047}, {x_pos, y_pos, 0.1}, {-0.23, 0.25, 0.12}};
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
		}
		
	}
	else if(class_id == YELLOW_LEMON){
		if (current_position.z<0.75){
			float PATH[][3] ={{current_position.x,current_position.y, current_position.z} , {x_pos, y_pos,0.047}, {x_pos, y_pos, 0.10}, {-0.23, 0.17, 0.12}};
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
		}
		else{
			float PATH[][3] ={{0.2225, 0.0, 0.24875}, {x_pos, y_pos, 0.047}, {x_pos, y_pos, 0.10},{-0.23, 0.17, 0.12} };
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
			
		}
	}
	else if(class_id == BAD_LEMON){
		if (current_position.z<0.75){
			float PATH[][3] ={{current_position.x,current_position.y, current_position.z} , {x_pos, y_pos, 0.047}, {x_pos, y_pos, 0.10}, {-0.23, 0.35, 0.12}};
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
		}
		else {
			float PATH[][3] ={{0.2225, 0.0, 0.24875}, {x_pos, y_pos, 0.047}, {x_pos, y_pos,0.10}, {-0.23, 0.35, 0.12}};
			int rows = 4;
			int cols = 3;
			c_pick = 1;
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < cols; j++)
							path[i][j] = PATH[i][j];
			path_size = rows;
			path_index = 0;
		}
	}
	class_id=0;
//	class_id++;
//	if(class_id>2) class_id=0;
}
void turn_motor(GPIO_PinState state){
	HAL_GPIO_WritePin(GPIOB, Motor_Enable_Pin,state);
}
void middle_move(void);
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
	DWT_Init();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	
	servo_set_angle(PLACE_ANGLE);
	HAL_UART_Receive_IT(&huart1 , &rx_byte , 1) ; 
	
	enable_stepper();
	//HAL_Delay(7000);
	turn_motor(ON);
	//HAL_GPIO_WritePin(GPIOB, Motor_Enable_Pin,GPIO_PIN_RESET);
	//init_move();
//	for(int i =0;i<1600;i++){
//		step_motor(JOINT4, 1);
//		usleep(50);
//	}
	
	/* ===================================== TEST KINEMATIC ====================================*/
//	Position3D pos = {0.608,0.0,0.581};
//	EulerAngles angle = {0.0,1.047,-1.571};
//	inverse_kinematics_6dof(&pos, &angle,&q_); 
//	//joints_rad_to_deg(&q_);
//	forward_kinematics_6dof(&q_, &pos, &angle);
//	float temp[3] = { pos.x, pos.y, pos.z };
//	memcpy(current_position, temp, sizeof(temp));
//	current_angle[0] = angle.roll;
//	current_angle[1] = angle.pitch;
//	current_angle[2] = angle.yaw;
	
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
//		char temp[10];
//		sprintf(temp, " detect:%d\n", detect_flag);//HAL_GPIO_ReadPin(GPIOB, DETECT_Pin));
//		USART_SendString(USART1, temp);
//		HAL_Delay(10);
		// +========================= TEST SERVO =============================
	 // Quét t? 0 d?n 180 d?
//		for(int angle = 0; angle <= 90; angle += 10) {
//				servo_set_angle(angle);
//				HAL_Delay(500);
//		}
//		
//		// Quét ngu?c l?i
//		for(int angle = 90; angle >= 0; angle -= 10) {
//				servo_set_angle(angle);
//				HAL_Delay(500);
//		}
//			for(int i =0;i<1600;i++){
//				step_motor(JOINT4, 1);
//				usleep(50);
//			}
//			msleep(500);
//		GPIOC->ODR ^= 1<<13;
//		msleep(50);
//		GPIOC->ODR ^= 1<<13;
//		msleep(50);
//		HAL_GPIO_WritePin(GPIOB, pulse4_Pin, GPIO_PIN_SET);usleep(20);
//		HAL_GPIO_WritePin(GPIOB, dir4_Pin, (GPIO_PIN_SET));
//		HAL_GPIO_WritePin(GPIOB, pulse4_Pin, GPIO_PIN_RESET);usleep(20);
//		step_motor(JOINT4, 1);
//		usleep(100);

		//===============================> Classify lemon <=========================================
//		if(STATE == IDLE){
//			HAL_GPIO_WritePin(GPIOB, Motor_Enable_Pin,GPIO_PIN_RESET);
//		}
//	
		time_wait = HAL_GetTick()-start_time;
		if(time_wait>=time_out &&  current_position.z<0.75&& (STATE==IDLE) && start_flag==0) final_move();
		if(STATE==IDLE){
			USART_sendByte('R');
			HAL_Delay(500);
		}
		else {
			USART_sendByte('R');
		}
		
		if((STATE==IDLE) && HAL_GPIO_ReadPin(GPIOB, DETECT_Pin)==GPIO_PIN_RESET ){// tao lai quy dao duong di
			lemon_detection(); // se tao quy dao duong di , luu o bien path[]
			if(path_size!=0) {
				
				STATE = READY;
			}
			//detect_flag = 0;
		}
		
		//---------------
		if(HAL_GPIO_ReadPin(GPIOB, DETECT_Pin)==GPIO_PIN_SET){
		  turn_motor(ON);
		}else turn_motor(OFF);
		//---------------
		
		if((STATE==READY||STATE ==RUNING)&& path_size!=0 ){
			STATE = RUNING;
			//if(current_position.z>0.75) init_move();
			if (path_index == 0 && current_position.z>0.75){
				// go to init config
				init_move();
			}
//			if(path_size==0) lemon_detection
			if (path_size !=0) FOLLOW();
			//FOLLOW_SMOOTH();
			//FOLLOW_BSPLINE();
//			if (path_index <=path_size -1){
//				USART_sendByte('R'); // gui de cap nhap class_id 
//			}
			if(path_index==path_size-1) {
				servo_set_angle(PLACE_ANGLE);
				//USART_SendString(USART1, "END\n");
				STATE = IDLE;
				HAL_Delay(1000);
				xyz_copy(&current_position, path[path_index]);
				start_time = HAL_GetTick();
				path_size=0;
				path_index=0;
				c_pick=0;
				//final_move();
//				if(detect_flag==0){
//					middle_move();
//				}
				//
			}
			else if(path_index==c_pick && c_pick!=0){
				servo_set_angle(PICK_ANGLE);
				last_interrupt_time = HAL_GetTick();
				HAL_Delay(1000);
				
			}
			else if(path_index==c_pick+1 &&c_pick!=0){
				if(HAL_GPIO_ReadPin(GPIOB, DETECT_Pin)==GPIO_PIN_SET) turn_motor(ON);
				 // gap xong thi chay tiep dong co
			}
		}
		//==================================================================================
		
		if(done_flag == 1){
			for (int i=1;i<=4;i++){
					GPIOC->ODR ^=1<<13;
					HAL_Delay(30);
			}
			
			int indexPath = 0, indexBuffer = 0;
			char _buffer[30];
			int inside_braces = 0;  // Flag d? ki?m tra có dang trong d?u ngo?c nh?n không
			
			for(int i = 0; i < sizestr; i++){
					
					if(buffer[i] == '{'){
							inside_braces = 1;
							indexBuffer = 0;  // Reset buffer khi b?t d?u nhóm m?i
							memset(_buffer, 0, 30);
							_buffer[indexBuffer++] = buffer[i];  // Bao g?m d?u '{'
					}
					else if(buffer[i] == '}'){
							if(inside_braces){
									_buffer[indexBuffer++] = buffer[i];  // Bao g?m d?u '}'
									_buffer[indexBuffer] = '\0';
									
									// Phân tích cú pháp và luu vào path[indexPath]
									stringToTable(_buffer, indexBuffer, path[indexPath]);
									indexPath++;
									
									inside_braces = 0;  // K?t thúc nhóm
							}
					}
					else if(inside_braces){
							_buffer[indexBuffer++] = buffer[i];
					}
			}
			path_size = indexPath;
			for (int i=1;i<=4;i++){
					GPIOC->ODR ^=1<<13;
					HAL_Delay(30);
			}
			done_flag=0;
		}
		if (start_flag==1&&path_size>0){
			// ===========================begin moving =========================
			//EulerAngles target_euler = {0.0f, 0.0f , -PI/2};
//			for (int i=1;i<=4;i++){
//					GPIOC->ODR ^=1<<13;
//					HAL_Delay(30);
//			}
			if (path_index == 0 ){
				// go to init config
				init_move();
			}
			//FOLLOW_ENHANCED();
			//execute_adaptive_trajectory(path, 20, 1000.0f, 0.3f);
			//execute_smooth_trajectory(path, 20, 1000.0f, 100.0f);
			FOLLOW();
			//FOLLOW_SMOOTH();
			//FOLLOW_BSPLINE();
			if(path_index==path_size-1) {
				servo_set_angle(PLACE_ANGLE);
				USART_SendString(USART1, "END\n");
				HAL_Delay(1000);
				final_move();
				start_flag = 0; // end following
				//xyz_copy(&current_position, path[path_index]);
//				for (int i=1;i<=6;i++){
//						GPIOC->ODR ^=1<<13;
//						HAL_Delay(30);
//				}
			}
			else if(path_index == c_pick && c_pick!=0){
				servo_set_angle(PICK_ANGLE);
				HAL_Delay(1000);
			}
			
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
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 96;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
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
  htim1.Init.Prescaler = 999;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1999;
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
  sConfigOC.Pulse = 0;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, pulse1_Pin|dir1_Pin|pulse2_Pin|dir2_Pin
                          |pulse3_Pin|dir3_Pin|enable_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, dir6_Pin|pulse6_Pin|dir5_Pin|pulse5_Pin
                          |dir4_Pin|pulse4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : pulse1_Pin dir1_Pin pulse2_Pin dir2_Pin
                           pulse3_Pin dir3_Pin enable_Pin */
  GPIO_InitStruct.Pin = pulse1_Pin|dir1_Pin|pulse2_Pin|dir2_Pin
                          |pulse3_Pin|dir3_Pin|enable_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : DETECT_Pin */
  GPIO_InitStruct.Pin = DETECT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DETECT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Motor_Enable_Pin */
  GPIO_InitStruct.Pin = Motor_Enable_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Motor_Enable_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : dir6_Pin pulse6_Pin dir5_Pin pulse5_Pin
                           dir4_Pin pulse4_Pin */
  GPIO_InitStruct.Pin = dir6_Pin|pulse6_Pin|dir5_Pin|pulse5_Pin
                          |dir4_Pin|pulse4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
float normalize_angle_rad(float angle) {
    while (angle > PI) angle -= 2.0f * PI;
    while (angle < -PI) angle += 2.0f * PI;
    return angle;
}

float normalize_angle_deg(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

float sign(float x) {
    return (x > 0) - (x < 0);
}

float safe_acos(float x) {
    if (x > 1.0f) return 0.0f;
    if (x < -1.0f) return PI;
    return acosf(x);
}

float safe_asin(float x) {
    if (x > 1.0f) return PI/2.0f;
    if (x < -1.0f) return -PI/2.0f;
    return asinf(x);
}

int is_within_limits(float angle, float min_limit, float max_limit) {
    return (angle >= min_limit && angle <= max_limit);
}

// Optimized atan2 with minimum rotation
float atan2_with_min_rotation(float y, float x, float prev_angle) {
    float new_angle = atan2f(y, x);
    new_angle = normalize_angle_rad(new_angle);
    
    float diff = normalize_angle_rad(new_angle - prev_angle);
    float optimized_angle = prev_angle + diff;
    
    return normalize_angle_rad(optimized_angle);
}
// Build transformation matrix from position and Euler angles
void build_matrix(const Position3D* pos, const EulerAngles* euler, Matrix4x4* matrix) {
    float cr = cosf(euler->roll), sr = sinf(euler->roll);
    float cp = cosf(euler->pitch), sp = sinf(euler->pitch);
    float cy = cosf(euler->yaw), sy = sinf(euler->yaw);
    
   // Rotation matrix (XYZ convention)
    matrix->m[0][0] = cp * cy;
    matrix->m[0][1] = -cp * sy;
    matrix->m[0][2] = sp;
    matrix->m[0][3] = pos->x;
    
    matrix->m[1][0] = sr * sp * cy + cr * sy;
    matrix->m[1][1] = -sr * sp * sy + cr * cy;
    matrix->m[1][2] = -sr * cp;
    matrix->m[1][3] = pos->y;
    
    matrix->m[2][0] = -cr * sp * cy + sr * sy;
    matrix->m[2][1] = cr * sp * sy + sr * cy;
    matrix->m[2][2] = cr * cp;
    matrix->m[2][3] = pos->z;
    
    matrix->m[3][0] = matrix->m[3][1] = matrix->m[3][2] = 0.0f;
    matrix->m[3][3] = 1.0f;
}
// Extract Euler angles from rotation matrix
void matrix_to_euler(const Matrix4x4* matrix, EulerAngles* euler) {
    float r02 = matrix->m[0][2];

    // Gi?i h?n d? tránh sai s? domain c?a asin
    if (r02 > 1.0f) r02 = 1.0f;
    if (r02 < -1.0f) r02 = -1.0f;

    euler->pitch = asinf(r02);  // pitch = asin(R[0][2])

    float cp = cosf(euler->pitch);

    if (fabsf(cp) > 1e-6f) {
        // Không b? gimbal lock
        euler->roll = atan2f(-matrix->m[1][2], matrix->m[2][2]);  // roll = atan2(-R[1][2], R[2][2])
        euler->yaw  = atan2f(-matrix->m[0][1], matrix->m[0][0]);  // yaw  = atan2(-R[0][1], R[0][0])
    } else {
        // Gimbal lock: pitch g?n ±90°, cp ˜ 0
        euler->roll = 0.0f;
        euler->yaw  = atan2f(matrix->m[1][0], matrix->m[1][1]);  // M?t cách ch?n h?p lý
    }
}
// Forward kinematics for 6-DOF robot
void forward_kinematics_6dof(const JointAngles* q, Position3D* position, EulerAngles* euler) {
    float c1 = cosf(q->q[0]), s1 = sinf(q->q[0]);
    float c2 = cosf(q->q[1]), s2 = sinf(q->q[1]);
    float c3 = cosf(q->q[2]), s3 = sinf(q->q[2]);
    float c4 = cosf(q->q[3]), s4 = sinf(q->q[3]);
    float c5 = cosf(q->q[4]), s5 = sinf(q->q[4]);
    float c6 = cosf(q->q[5]), s6 = sinf(q->q[5]);
    
    float a1 = robot_params.a[0], a2 = robot_params.a[1];
    float a3 = robot_params.a[2], a4 = robot_params.a[3], a5 = robot_params.a[4];
//    float d1 = robot_params.d[0];
    
    float c23 = cosf(q->q[1] + q->q[2]);
    float s23 = sinf(q->q[1] + q->q[2]);
    
    // Position calculation
    position->x = a5*(s1*s4*s5 + c23*c1*c5 - c1*c2*c4*s3*s5 - c1*c3*c4*s2*s5) + a2*c1*c2 + c23*c1*(a3 + a4);
    position->y = c23*s1*(a3 + a4) - a5*(c1*s4*s5 - c23*c5*s1 + c2*c4*s1*s3*s5 + c3*c4*s1*s2*s5) + a2*c2*s1;
    position->z = a1 + s23*(a3 + a4) + a2*s2 + a5*(s23*c5 + c23*c4*s5);
    
    // Orientation calculation (simplified)
    Matrix4x4 transform;
    
    // Build rotation matrix
    transform.m[0][0] = c6*(c4*s1 + c1*c2*s3*s4 + c1*c3*s2*s4) + s6*(c23*c1*s5 - c5*s1*s4 + c1*c2*c4*c5*s3 + c1*c3*c4*c5*s2);
    transform.m[0][1] = c6*(c23*c1*s5 - c5*s1*s4 + c1*c2*c4*c5*s3 + c1*c3*c4*c5*s2) - s6*(c4*s1 + c1*c2*s3*s4 + c1*c3*s2*s4);
    transform.m[0][2] = c23*c1*c5 - s5*(c1*c2*c4*s3 - s1*s4 + c1*c3*c4*s2);
    
    transform.m[1][0] = c6*(c2*s1*s3*s4 - c1*c4 + c3*s1*s2*s4) + s6*(c23*s1*s5 + c1*c5*s4 + c2*c4*c5*s1*s3 + c3*c4*c5*s1*s2);
    transform.m[1][1] = c6*(c23*s1*s5 + c1*c5*s4 + c2*c4*c5*s1*s3 + c3*c4*c5*s1*s2) - s6*(c2*s1*s3*s4 - c1*c4 + c3*s1*s2*s4);
    transform.m[1][2] = c23*c5*s1 - s5*(c1*s4 + c2*c4*s1*s3 + c3*c4*s1*s2);
    
    transform.m[2][0] = s6*(s23*s5 - c23*c4*c5) - c23*c6*s4;
    transform.m[2][1] = c6*(s23*s5 - c23*c4*c5) + c23*s4*s6;
    transform.m[2][2] = s23*c5 + c23*c4*s5;
    
    matrix_to_euler(&transform, euler);
}
// Inverse kinematics for 6-DOF robot
int inverse_kinematics_6dof(const Position3D* position, const EulerAngles* euler, JointAngles* q) {
    Matrix4x4 matrix;
    build_matrix(position, euler, &matrix);
    
    float r11 = matrix.m[0][0], r12 = matrix.m[0][1], r13 = matrix.m[0][2], px = matrix.m[0][3];
    float r21 = matrix.m[1][0], r22 = matrix.m[1][1], r23 = matrix.m[1][2], py = matrix.m[1][3];
    float r31 = matrix.m[2][0], r32 = matrix.m[2][1], r33 = matrix.m[2][2], pz = matrix.m[2][3];
    
    // Wrist position
    float wrist_x = px - r13 * robot_params.a[4];
    float wrist_y = py - r23 * robot_params.a[4];
    float wrist_z = pz - r33 * robot_params.a[4];
    
    // Joint 1
    if (trajectory_initialized) {
        q->q[0] = atan2_with_min_rotation(wrist_y, wrist_x, prev_joint_angles.q[0]);
    } else {
        q->q[0] = atan2f(wrist_y, wrist_x);
    }
    
    // Joint 3
    float r = sqrtf(wrist_x*wrist_x + wrist_y*wrist_y);
    float s = wrist_z - robot_params.a[0];
    float cos_q3 = (s*s + r*r - robot_params.a[1]*robot_params.a[1] - 
                   (robot_params.a[2] + robot_params.a[3])*(robot_params.a[2] + robot_params.a[3])) /
                   (2 * robot_params.a[1] * (robot_params.a[2] + robot_params.a[3]));
    
    q->q[2] = -safe_acos(cos_q3);
    
    // Joint 2
    float sin_q2 = ((robot_params.a[1] + (robot_params.a[2] + robot_params.a[3])*cosf(q->q[2]))*s - 
                   (robot_params.a[2] + robot_params.a[3])*sinf(q->q[2])*r) / (r*r + s*s);
    q->q[1] = safe_asin(sin_q2);
    
    if (!is_within_limits(q->q[1], (-125.0f + 90.0f)*DEG_TO_RAD, (125.0f + 90.0f)*DEG_TO_RAD)) {
        q->q[1] = PI - q->q[1];
    }
    
    // Joints 4, 5, 6
    float c23 = cosf(q->q[1] + q->q[2]);
    float s23 = sinf(q->q[1] + q->q[2]);
    float c1 = cosf(q->q[0]);
    float s1 = sinf(q->q[0]);
    
    if (trajectory_initialized) {
        q->q[3] = atan2_with_min_rotation(r13*s1 - r23*c1, 
                                         r33*c23 - r13*s23*c1 - r23*s23*s1, 
                                         prev_joint_angles.q[3]);
        q->q[5] = atan2_with_min_rotation(r31*s23 + r11*c23*c1 + r21*c23*s1,
                                         r32*s23 + r12*c23*c1 + r22*c23*s1,
                                         prev_joint_angles.q[5]);
    } else {
        q->q[3] = atan2f(r13*s1 - r23*c1, r33*c23 - r13*s23*c1 - r23*s23*s1);
        q->q[5] = atan2f(r31*s23 + r11*c23*c1 + r21*c23*s1, r32*s23 + r12*c23*c1 + r22*c23*s1);
    }
    
    float c5 = r33*s23 + r13*c23*c1 + r23*c23*s1;
    q->q[4] = atan2f(sqrtf(1 - c5*c5), c5);
    
    return 1; // Success
}
// Generate quintic trajectory parameters
void get_quintic_trajectory(const float* q0, const float* qT, float T, TrajectoryParams* params) {
//  char temp[20];
//	sprintf(temp,"q4:%.2f\n", qT[3]);
//	USART_SendString(USART1, temp);  
	for (int i = 0; i < DOF; i++) {
        float delta = qT[i] - q0[i];
        
        // Handle angle wrapping
        if (fabsf(delta) > PI) {
						
//						sprintf(temp,"delta:%.2f\n", delta);
//						USART_SendString(USART1, temp);
            delta = delta - sign(delta) * 2.0f * PI;
        }
        
        params->a[i] = 6.0f * delta / powf(T, 5);
        params->b[i] = -15.0f * delta / powf(T, 4);
        params->c[i] = 10.0f * delta / powf(T, 3);
        params->d[i] = 0.0f;
        params->e[i] = 0.0f;
        params->f[i] = q0[i];
    }
}
void get_quintic_trajectory2(const float* q0, const float* qT, float T, TrajectoryParams* params,uint8_t is_pos) {
    for (int i = 0; i < 3; i++) {
        float delta = qT[i] - q0[i];
        
        // Handle angle wrapping
				if (is_pos==0) {
					if (fabsf(delta) > PI) {
							delta = delta - sign(delta) * 2.0f * PI;
					}
				}
        
        params->a[i] = 6.0f * delta / powf(T, 5);
        params->b[i] = -15.0f * delta / powf(T, 4);
        params->c[i] = 10.0f * delta / powf(T, 3);
        params->d[i] = 0.0f;
        params->e[i] = 0.0f;
        params->f[i] = q0[i];
    }
}
// Evaluate quintic trajectory at time t
float evaluate_quintic_trajectory(const TrajectoryParams* params, float t, int dof) {
    //for (int i = 0; i < DOF; i++) {
	float q ;
	q = params->a[dof] * powf(t, 5) +
				 params->b[dof] * powf(t, 4) +
				 params->c[dof] * powf(t, 3) +
				 params->d[dof] * powf(t, 2) +
				 params->e[dof] * t +
				 params->f[dof];
	
	q = normalize_angle_rad(q);
	return q;
    //}
}
void evaluate_quintic_trajectory2(const TrajectoryParams* params, float t, float* q,uint8_t is_pos) {
    for (int i = 0; i < 3; i++) {

			q[i] = params->a[i] * powf(t, 5) +
						 params->b[i] * powf(t, 4) +
						 params->c[i] * powf(t, 3) +
						 params->d[i] * powf(t, 2) +
						 params->e[i] * t +
						 params->f[i];
			
			if(is_pos==0) q[i] = normalize_angle_rad(q[i]);
	
    }
}
// Move in joint space (absolute joint movement)
int move_abs_j(const JointAngles* q0, const JointAngles* qT, float T, int* num_points) {
    float dt = 0.01f; // 10ms time step
    *num_points = (int)ceilf(T / dt) + 1;
    
    if (*num_points > MAX_TRAJ_POINTS) {
        *num_points = MAX_TRAJ_POINTS;
    }
    
    TrajectoryParams params;
    get_quintic_trajectory(q0->q, qT->q, T, &params);
    
    float t = 0.0f;
    for (int i = 0; i < *num_points - 1; i++) {
				for(int j=0; j<6;j++){
					qtraj[j][i] = evaluate_quintic_trajectory(&params, t, j);
				}
       
        t += dt;
    }
		for(int j=0; j<6;j++){
			qtraj[j][*num_points - 1] = evaluate_quintic_trajectory(&params, T, j);
		}
    //evaluate_quintic_trajectory(&params, T, qtraj[*num_points - 1]);
    
    return 1;
}
// Move in Cartesian space (linear movement)
int move_l(const JointAngles* q0, const Position3D* target_pos, const EulerAngles* target_euler, float T, int* num_points) {
    // Get current end-effector pose
    Position3D current_pos;
    EulerAngles current_euler;
    forward_kinematics_6dof(q0, &current_pos, &current_euler);
    
    float dt = 0.01f; // 10ms time step
    *num_points = (int)ceilf(T / dt) + 1;
    
    if (*num_points > MAX_TRAJ_POINTS) {
        *num_points = MAX_TRAJ_POINTS;
    }
    
    // Generate trajectory parameters for position and orientation
    float pos_start[3] = {current_pos.x, current_pos.y, current_pos.z};
    float pos_end[3] = {target_pos->x, target_pos->y, target_pos->z};
    float euler_start[3] = {current_euler.roll, current_euler.pitch, current_euler.yaw};
    float euler_end[3] = {target_euler->roll, target_euler->pitch, target_euler->yaw};
    
    TrajectoryParams pos_params, euler_params;
    get_quintic_trajectory2(pos_start, pos_end, T, &pos_params, 1);
    get_quintic_trajectory2(euler_start, euler_end, T, &euler_params, 0);
    
    float t = 0.0f;
    for (int i = 0; i < *num_points - 1; i++) {
        float pos_interp[3], euler_interp[3];
				
        evaluate_quintic_trajectory2(&pos_params, t, pos_interp, 1);
        evaluate_quintic_trajectory2(&euler_params, t, euler_interp, 0);
        
        Position3D pos = {pos_interp[0], pos_interp[1], pos_interp[2]};
        EulerAngles euler = {euler_interp[0], euler_interp[1], euler_interp[2]};
        JointAngles q;
        
        if (inverse_kinematics_6dof(&pos, &euler, &q)) {
            for (int j = 0; j < DOF; j++) {
                qtraj[j][i] = q.q[j];
            }
        }
        
        t += dt;
    }
    
    // Final point
    JointAngles q_final;
    if (inverse_kinematics_6dof(target_pos, target_euler, &q_final)) {
        for (int j = 0; j < DOF; j++) {
            qtraj[j][*num_points - 1] = q_final.q[j];
        }
    }
    
    return 1;
}
// Move to target pose using joint interpolation
int move_j(const JointAngles* q0, const Position3D* target_pos, const EulerAngles* target_euler, float T, int* num_points) {
    JointAngles qT;
    if (!inverse_kinematics_6dof(target_pos, target_euler, &qT)) {
        return 0; // Failed to solve inverse kinematics
    }
    
    return move_abs_j(q0, &qT, T, num_points);
}
// Update previous joint angles for trajectory continuity
void update_previous_joint_angles(const JointAngles* q) {
    prev_joint_angles = *q;
    trajectory_initialized = 1;
		xyz_copy(&current_position, path[path_index]);
}
// Convert degrees to radians for joint angles
void joints_deg_to_rad(JointAngles* q) {
    for (int i = 0; i < DOF; i++) {
        q->q[i] *= DEG_TO_RAD;
    }
}
// Convert radians to degrees for joint angles
void joints_rad_to_deg(JointAngles* q) {
    for (int i = 0; i < DOF; i++) {
        q->q[i] *= RAD_TO_DEG;
    }
}
void step_motor(int axis, int direction){
	
	switch(axis) {
        case JOINT1:
					HAL_GPIO_WritePin(GPIOA, dir1_Pin, (direction==0 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOA, pulse1_Pin, GPIO_PIN_SET);
					usleep(1);
					HAL_GPIO_WritePin(GPIOA, pulse1_Pin, GPIO_PIN_RESET);
					break;
				case JOINT2:
					HAL_GPIO_WritePin(GPIOA, dir2_Pin, (direction==1 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOA, pulse2_Pin, GPIO_PIN_SET);
					usleep(1);
					HAL_GPIO_WritePin(GPIOA, pulse2_Pin, GPIO_PIN_RESET);
					break;
				case JOINT3:
					HAL_GPIO_WritePin(GPIOA, dir3_Pin, (direction==1 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOA, pulse3_Pin, GPIO_PIN_SET);
					usleep(1);
					HAL_GPIO_WritePin(GPIOA, pulse3_Pin, GPIO_PIN_RESET);
					break;
				case JOINT4:
					HAL_GPIO_WritePin(GPIOB, dir4_Pin, (direction==1 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOB, pulse4_Pin, GPIO_PIN_SET);
					usleep(1);//usleep(20);
					HAL_GPIO_WritePin(GPIOB, pulse4_Pin, GPIO_PIN_RESET);
					break;
				case JOINT5:
					HAL_GPIO_WritePin(GPIOB, dir5_Pin, (direction==1 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOB, pulse5_Pin, GPIO_PIN_SET);
					usleep(1);
					HAL_GPIO_WritePin(GPIOB, pulse5_Pin, GPIO_PIN_RESET);
					break;
				case JOINT6:
					HAL_GPIO_WritePin(GPIOB, dir6_Pin, (direction==1 ? GPIO_PIN_SET:GPIO_PIN_RESET));
					HAL_GPIO_WritePin(GPIOB, pulse6_Pin, GPIO_PIN_SET);
					usleep(1);
					HAL_GPIO_WritePin(GPIOB, pulse6_Pin, GPIO_PIN_RESET);
					break;
				
	}
}
// 6-DOF synchronized Bresenham algorithm
void bresenham_6dof(const JointAngles* start, const JointAngles* end, float feedrate_units_per_min, float distance) {
    // Calculate absolute differences in steps for each axis
    int steps[DOF];
    int direction[DOF];
    
    for (int i = 0; i < DOF; i++) {
        float diff_units;
        
				diff_units = (end->q[i] - start->q[i]) * RAD_TO_DEG;
				
        if(diff_units>180){
					diff_units = diff_units-360;
				}
				else if(diff_units<-180){
					diff_units = diff_units+360;
				}
				
        steps[i] = (int)roundf(fabsf(diff_units) * axis_steps_per_unit[i]);
        direction[i] = (diff_units >= 0) ? 0 : 1;
    }
    
    // Find the axis with maximum steps (dominant axis)
    int max_steps = 0;
    for (int i = 0; i < DOF; i++) {
        if (steps[i] >= max_steps) {
            max_steps = steps[i];
        }
    }
    
    if (max_steps == 0) return; // No movement needed
    
    // Calculate delay time between steps for feedrate control
    float total_distance = 0.0f;
    for (int i = 0; i < 3; i++) {
        float diff = end->q[i] - start->q[i];
        total_distance += diff * diff;
    }
    //total_distance = sqrtf(total_distance);
    
    // Calculate delay in microseconds per step
    float delay_time_us = (60.0f * 1000000.0f) / (feedrate_units_per_min * max_steps / distance);
    if (delay_time_us < 10.0f) delay_time_us = 10.0f; // Minimum delay for stepper response
   
    // Bresenham error terms for each axis
    int error[DOF] = {0};
    
//    // Initialize error terms
//    for (int i = 0; i < DOF; i++) {
//        error[i] = max_steps / 2;
//    }
//    
    // Execute synchronized movement
    for (int step = 0; step < max_steps; step++) {
        // Check each axis and step if needed
        for (int axis = 0; axis < DOF; axis++) {
            error[axis] += steps[axis];
            if (error[axis] >= max_steps) {
                error[axis] -= max_steps;
                step_motor(axis, direction[axis]);
            }
        }
          
        // Delay for speed control
        if (delay_time_us > 0) {
            // Use delay function appropriate for your platform
            // delayMicroseconds((int)delay_time_us); // For Arduino
            usleep((int)delay_time_us); // For systems with usleep
        }
    }
}
void execute_trajectory_bresenham(int num_points, float feedrate_mm_per_min, float distance) {
    if (num_points < 2) return;
    
    for (int i = 0; i < num_points - 1; i++) {
        JointAngles start, end;
        
        // Get start and end joint angles for this segment
        for (int j = 0; j < DOF; j++) {
            start.q[j] = qtraj[j][i];
            end.q[j] = qtraj[j][i + 1];
        }
        
        // Execute movement using Bresenham
        bresenham_6dof(&start, &end, feedrate_mm_per_min, distance);
    }
}
// Example usage function
void init_move(void) {
    // Initialize the trajectory system
    //init_trajectory_system();
    Position3D target_pos ;
    EulerAngles target_euler ;
    // Define current joint angles (in degrees, will be converted to radians)
    JointAngles current_joints = {.q = {0, 90, 0, 0, 0, 0}};
    joints_deg_to_rad(&current_joints);
		update_previous_joint_angles(&current_joints);
    JointAngles target_joints = {.q = {0, 90, -90, 0, 90, 0}};
		joints_deg_to_rad(&target_joints);
//		char temp[20];
//		sprintf(temp,"q4_1:%.2f\n", target_joints.q[3]);
//		USART_SendString(USART1, temp);
		forward_kinematics_6dof(&target_joints, &target_pos, &target_euler);
		
    // Define target position and orientation
    
    float distance = 0.3;
    // Generate trajectory
    int num_points;
    if (move_j(&current_joints, &target_pos, &target_euler, 2.0f, &num_points)) {
        //printf("Trajectory generated with %d points\n", num_points);
        
        // Execute trajectory using Bresenham interpolation
        execute_trajectory_bresenham(num_points, 1000.0f, distance); // 1000 mm/min feedrate
    }
    
    // Update previous joint angles for next trajectory
    JointAngles final_joints;
    for (int i = 0; i < DOF; i++) {
        final_joints.q[i] = qtraj[i][num_points - 1];
    }
    update_previous_joint_angles(&final_joints);
}
//void middle_move(){
//	JointAngles current_joints;
//	Position3D target_pos;
//	EulerAngles target_euler={-PI, 0.0f,PI/2};
//	
//	//xyz_copy(&current_position, path[path_index]);
//	inverse_kinematics_6dof(&current_position,&target_euler, &current_joints);
//	
//	Position3D mid_position;
//	EulerAngles mid_euler;
//	JointAngles mid_joint = {.q={-90, 90,-90, 0, 90, 0} };
//	forward_kinematics_6dof(&mid_joint, &mid_position,&mid_euler); 
//	target_pos = mid_position;
//	//xyz_copy(&target_pos, &mid_position);
//	int numpoints = 0;
//	float diffx = target_pos.x -  current_position.x;
//	float diffy = target_pos.y -  current_position.y;
//	float diffz = target_pos.z -  current_position.z;
//	float distance = sqrtf(diffx*diffx+diffy*diffy+diffz*diffz);
//	float T = distance*10;
//	float feed_rate;
//	
//	T =  distance*40;
//	feed_rate = 1500;
//	
//	if(move_l(&current_joints,&target_pos, &target_euler,T,&numpoints)){
//		execute_trajectory_bresenham(numpoints, feed_rate, distance); // 1500 mm/min feedrate
//	}
//	JointAngles final_joints;
//	for (int i = 0; i < DOF; i++) {
//			final_joints.q[i] = qtraj[i][numpoints - 1];
//	}
//	update_previous_joint_angles(&final_joints);
//}
void middle_move(){
	float PATH[][3] ={{current_position.x,current_position.y, current_position.z} , {0,0.2225,0.2487}};
	int rows = 2;
	int cols = 3;
	c_pick = 1;
	for (int i = 0; i < rows; i++)
		for (int j = 0; j < cols; j++)
					path[i][j] = PATH[i][j];
	path_size = rows;
	path_index = 0;
	STATE=READY;
}
void final_move(){
	// Initialize the trajectory system
    //init_trajectory_system();
    Position3D target_pos ;
    EulerAngles target_euler ;
    // Define current joint angles (in degrees, will be converted to radians)
		GPIOC->ODR &=~(1<<13);
    JointAngles current_joints = prev_joint_angles;//{.q = {0, 90, 0, 0, 0, 0}};
    //joints_deg_to_rad(&current_joints);
		update_previous_joint_angles(&current_joints);
    //JointAngles target_joints = {.q = {-180, 90, 0, 0, 0, -180}};
		JointAngles target_joints = current_joints;
		target_joints.q[1] = PI/2;
		//target_joints.q[2] = 0;
		//joints_deg_to_rad(&target_joints);
//		char temp[20];
//		sprintf(temp,"q4_1:%.2f\n", target_joints.q[3]);
//		USART_SendString(USART1, temp);
		forward_kinematics_6dof(&target_joints, &target_pos, &target_euler);
		
    // Define target position and orientation
    
    float distance = 0.5;
    // Generate trajectory
    int num_points;
    if (move_j(&current_joints, &target_pos, &target_euler, 2.0f, &num_points)) {
        //printf("Trajectory generated with %d points\n", num_points);
        
        // Execute trajectory using Bresenham interpolation
        execute_trajectory_bresenham(num_points,1000.0f, distance); // 1000 mm/min feedrate
    }
    
		// =====================================================
		current_joints = target_joints;//{.q = {0, 90, 0, 0, 0, 0}};
    //joints_deg_to_rad(&current_joints);
		update_previous_joint_angles(&current_joints);
    JointAngles target_joints2 = {.q = {-180, 90, 0, 0, 0, -180}};
		joints_deg_to_rad(&target_joints2);
//		char temp[20];
//		sprintf(temp,"q4_1:%.2f\n", target_joints.q[3]);
//		USART_SendString(USART1, temp);
		forward_kinematics_6dof(&target_joints2, &target_pos, &target_euler);
		
    // Define target position and orientation
    
    
    // Generate trajectory
		
    if (move_j(&current_joints, &target_pos, &target_euler, 2.0f, &num_points)) {
        //printf("Trajectory generated with %d points\n", num_points);
        
        // Execute trajectory using Bresenham interpolation
        execute_trajectory_bresenham(num_points, 1500.0f, distance); // 1000 mm/min feedrate
    }
    // Update previous joint angles for next trajectory
    JointAngles final_joints;
    for (int i = 0; i < DOF; i++) {
        final_joints.q[i] = qtraj[i][num_points - 1];
    }
    update_previous_joint_angles(&final_joints);
		current_position.x=0;current_position.y=0;current_position.z=0.855;
		//GPIOC->ODR |=1<<13;
}
inline void xyz_copy(Position3D *target, float* from){
	target->x = from[0];
	target->y = from[1];
	target->z = from[2];
}
void FOLLOW(){
	JointAngles current_joints;
	Position3D target_pos;
	EulerAngles target_euler={-PI, 0.0f,PI/2};
	
	if (path_index<path_size-1){
		
		
		xyz_copy(&current_position, path[path_index]);
		inverse_kinematics_6dof(&current_position,&target_euler, &current_joints);
		
		xyz_copy(&target_pos, path[path_index+1]);
		int numpoints = 0;
		float diffx = target_pos.x -  current_position.x;
		float diffy = target_pos.y -  current_position.y;
		float diffz = target_pos.z -  current_position.z;
		float distance = sqrtf(diffx*diffx+diffy*diffy+diffz*diffz);
		float T = distance*10;
		float feed_rate = 0;
		if (path_index == c_pick || start_flag==1) {
			T =  distance*30;
			feed_rate = 1000;
		}else{
			T =  distance*10;
			feed_rate = 6000;
		}
		if(move_l(&current_joints,&target_pos, &target_euler,T,&numpoints)){
			execute_trajectory_bresenham(numpoints, feed_rate, distance); // 1500 mm/min feedrate
		}
		JointAngles final_joints;
    for (int i = 0; i < DOF; i++) {
        final_joints.q[i] = qtraj[i][numpoints - 1];
    }
    update_previous_joint_angles(&final_joints);
		path_index++;
	}

}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	UNUSED(huart);
	static int buffer_index = 0;
	if (huart->Instance == USART1){
		if(rx_byte == 'X'){
			x_pos = atof(buffer);
			//USART_SendString(USART1, buffer);
			buffer_index=0;
			
		}
		else if(rx_byte == 'Y'){
			y_pos = atof(buffer);
			//USART_SendString(USART1, buffer);
			buffer_index=0;
			
		}
		else if(rx_byte == 'T'){
			c_pick = atoi(buffer);
			buffer_index =0;
			//return;
		}
		else if (rx_byte == 'L'){ // lemon detection 
			class_id = atoi(buffer);
			buffer_index = 0;
			char temp[5];
			sprintf(temp, "%dL", class_id);
			USART_SendString(USART1, temp);
		}
		else if(rx_byte =='S'){
			start_flag = 1;
			USART_SendString(USART1, "RUNING\n");
			//return;
		}
		else if(rx_byte != '\n') {
			buffer[buffer_index++] = rx_byte;
			
		}
		else{
			buffer[buffer_index] = '\0';
			sizestr = buffer_index;
			buffer_index = 0;
			done_flag = 1;
			path_index=0;
		}
	}
	HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}
// Tính v?n t?c t?i di?m via s? d?ng phuong pháp trung bình
// Tính v?n t?c t?i di?m via s? d?ng phuong pháp trung bình
void calculate_via_velocities(float (*path)[3], int path_size, float* velocities, float max_vel) {
    for (int i = 0; i < path_size; i++) {
        if (i == 0) {
            // Ði?m d?u: v?n t?c = 0
            velocities[3*i] = velocities[3*i+1] = velocities[3*i+2] = 0.0f;
        } else if (i == path_size - 1) {
            // Ði?m cu?i: v?n t?c = 0
            velocities[3*i] = velocities[3*i+1] = velocities[3*i+2] = 0.0f;
        } else {
            // Ði?m trung gian: v?n t?c trung bình c?a 2 vector k? nhau
            float v1[3], v2[3];
            
            // Vector hu?ng vào di?m i (t? di?m tru?c d?n di?m hi?n t?i)
            v1[0] = path[i][0] - path[i-1][0];
            v1[1] = path[i][1] - path[i-1][1];
            v1[2] = path[i][2] - path[i-1][2];
            
            // Vector hu?ng ra kh?i di?m i (t? di?m hi?n t?i d?n di?m sau)
            v2[0] = path[i+1][0] - path[i][0];
            v2[1] = path[i+1][1] - path[i][1];
            v2[2] = path[i+1][2] - path[i][2];
            
            // Chu?n hóa vectors
            float len1 = sqrtf(v1[0]*v1[0] + v1[1]*v1[1] + v1[2]*v1[2]);
            float len2 = sqrtf(v2[0]*v2[0] + v2[1]*v2[1] + v2[2]*v2[2]);
            
            if (len1 > 0.001f && len2 > 0.001f) {
                v1[0] /= len1; v1[1] /= len1; v1[2] /= len1;
                v2[0] /= len2; v2[1] /= len2; v2[2] /= len2;
                
                // V?n t?c trung bình
                velocities[3*i] = (v1[0] + v2[0]) * 0.5f * max_vel;
                velocities[3*i+1] = (v1[1] + v2[1]) * 0.5f * max_vel;
                velocities[3*i+2] = (v1[2] + v2[2]) * 0.5f * max_vel;
            } else {
                velocities[3*i] = velocities[3*i+1] = velocities[3*i+2] = 0.0f;
            }
        }
    }
}

// Hàm quintic trajectory v?i v?n t?c d?u/cu?i tùy ch?nh
void get_quintic_trajectory_with_vel(const float* q0, const float* qT, 
                                    const float* v0, const float* vT,
                                    float T, TrajectoryParams* params, uint8_t is_pos) {
    for (int i = 0; i < 3; i++) {
        float delta = qT[i] - q0[i];
        
        // Handle angle wrapping for orientation
        if (is_pos == 0) {
            if (fabsf(delta) > PI) {
                delta = delta - sign(delta) * 2.0f * PI;
            }
        }
        
        // Quintic polynomial: q(t) = at^5 + bt^4 + ct^3 + dt^2 + et + f
        // v?i di?u ki?n biên: q(0)=q0, q(T)=qT, v(0)=v0, v(T)=vT, a(0)=0, a(T)=0
        
        float T2 = T * T;
        float T3 = T2 * T;
        float T4 = T3 * T;
        float T5 = T4 * T;
        
        params->a[i] = (12.0f * delta - 6.0f * T * (v0[i] + vT[i])) / (2.0f * T5);
        params->b[i] = (-30.0f * delta + T * (16.0f * v0[i] + 14.0f * vT[i])) / (2.0f * T4);
        params->c[i] = (20.0f * delta - T * (12.0f * v0[i] + 8.0f * vT[i])) / (2.0f * T3);
        params->d[i] = 0.0f;  // gia t?c d?u = 0
        params->e[i] = v0[i];
        params->f[i] = q0[i];
    }
}

// Hàm FOLLOW du?c c?p nh?t v?i ki?u d? li?u float(*)[3]
void FOLLOW_SMOOTH() {
    static float* via_velocities = NULL;
    static int initialized = 0;
    
    // Kh?i t?o v?n t?c t?i các di?m via (ch? làm 1 l?n)
    if (!initialized && path_size > 0) {
        via_velocities = (float*)malloc(path_size * 3 * sizeof(float));
        calculate_via_velocities(path, path_size, via_velocities, 50.0f); // max_vel = 100 mm/s
        initialized = 1;
    }
    
    JointAngles current_joints;
    Position3D current_pos, target_pos;
    EulerAngles target_euler = {-PI, 0.0f, PI/2};
    
    if (path_index < path_size - 1) {
        if (path_index == 0) {
            init_move();
        }
        
        // Chuy?n t? float array sang Position3D
        current_pos.x = path[path_index][0];
        current_pos.y = path[path_index][1];
        current_pos.z = path[path_index][2];
        
        inverse_kinematics_6dof(&current_pos, &target_euler, &current_joints);
        
        target_pos.x = path[path_index + 1][0];
        target_pos.y = path[path_index + 1][1];
        target_pos.z = path[path_index + 1][2];
        
        // V?n t?c t?i di?m d?u và cu?i c?a do?n hi?n t?i
        float v_start[3] = {
            via_velocities[3 * path_index],
            via_velocities[3 * path_index + 1],
            via_velocities[3 * path_index + 2]
        };
        float v_end[3] = {
            via_velocities[3 * (path_index + 1)],
            via_velocities[3 * (path_index + 1) + 1],
            via_velocities[3 * (path_index + 1) + 2]
        };
        
        int numpoints = 0;
        float distance = calculate_distance(&current_pos, &target_pos);
        float T = distance * 40;
        
        if (move_l_smooth(&current_joints, &target_pos, &target_euler, 
                         v_start, v_end, T, &numpoints)) {
            execute_trajectory_bresenham(numpoints, 1500.0f, distance);
        }
        
        JointAngles final_joints;
        for (int i = 0; i < DOF; i++) {
            final_joints.q[i] = qtraj[i][numpoints - 1];
        }
        update_previous_joint_angles(&final_joints);
        path_index++;
    }
    
    // Gi?i phóng b? nh? khi hoàn thành
    if (path_index >= path_size - 1 && via_velocities) {
        free(via_velocities);
        via_velocities = NULL;
        initialized = 0;
    }
}

// Hàm move_l v?i v?n t?c tùy ch?nh
int move_l_smooth(const JointAngles* q0, const Position3D* target_pos, 
                 const EulerAngles* target_euler, const float* v_start, 
                 const float* v_end, float T, int* num_points) {
    
    Position3D current_pos;
    EulerAngles current_euler;
    forward_kinematics_6dof(q0, &current_pos, &current_euler);
    
    float dt = 0.01f;
    *num_points = (int)ceilf(T / dt) + 1;
    
    if (*num_points > MAX_TRAJ_POINTS) {
        *num_points = MAX_TRAJ_POINTS;
    }
    
    float pos_start[3] = {current_pos.x, current_pos.y, current_pos.z};
    float pos_end[3] = {target_pos->x, target_pos->y, target_pos->z};
    float euler_start[3] = {current_euler.roll, current_euler.pitch, current_euler.yaw};
    float euler_end[3] = {target_euler->roll, target_euler->pitch, target_euler->yaw};
    
    // V?n t?c góc = 0 t?i d?u và cu?i (có th? tùy ch?nh thêm)
    float euler_vel_start[3] = {0, 0, 0};
    float euler_vel_end[3] = {0, 0, 0};
    
    TrajectoryParams pos_params, euler_params;
		//get_quintic_trajectory2(pos_start, pos_end,  T, &pos_params, 1);
		//get_quintic_trajectory2(euler_start, euler_end, T, &euler_params, 0);
    get_quintic_trajectory_with_vel(pos_start, pos_end, v_start, v_end, T, &pos_params, 1);
    get_quintic_trajectory_with_vel(euler_start, euler_end, euler_vel_start, euler_vel_end, T, &euler_params, 0);
    
    float t = 0.0f;
    for (int i = 0; i < *num_points - 1; i++) {
        float pos_interp[3], euler_interp[3];
        
        evaluate_quintic_trajectory2(&pos_params, t, pos_interp, 1);
        evaluate_quintic_trajectory2(&euler_params, t, euler_interp, 0);
        
        Position3D pos = {pos_interp[0], pos_interp[1], pos_interp[2]};
        EulerAngles euler = {euler_interp[0], euler_interp[1], euler_interp[2]};
        JointAngles q;
        
        if (inverse_kinematics_6dof(&pos, &euler, &q)) {
            for (int j = 0; j < DOF; j++) {
                qtraj[j][i] = q.q[j];
            }
        }
        
        t += dt;
    }
    
    // Final point
    JointAngles q_final;
    if (inverse_kinematics_6dof(target_pos, target_euler, &q_final)) {
        for (int j = 0; j < DOF; j++) {
            qtraj[j][*num_points - 1] = q_final.q[j];
        }
    }
    
    return 1;
}

float calculate_distance(const Position3D* p1, const Position3D* p2) {
    float dx = p2->x - p1->x;
    float dy = p2->y - p1->y;
    float dz = p2->z - p1->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

#if B_SPLINE == 1 


// Tính toán knot vector cho B-spline
void calculate_knot_vector(int n, int p, float* knots) {
    // n = s? control points - 1
    // p = degree
    // m = n + p + 1 (s? knots - 1)
    
    int m = n + p + 1;
    
    // Clamped knot vector
    for (int i = 0; i <= p; i++) {
        knots[i] = 0.0f;
    }
    
    for (int i = p + 1; i <= n; i++) {
        knots[i] = (float)(i - p) / (float)(n - p + 1);
    }
    
    for (int i = n + 1; i <= m; i++) {
        knots[i] = 1.0f;
    }
}

// Basis function cho B-spline (Cox-de Boor recursion)
float basis_function(int i, int p, float t, float* knots) {
    if (p == 0) {
        return (t >= knots[i] && t < knots[i + 1]) ? 1.0f : 0.0f;
    }
    
    float left = 0.0f, right = 0.0f;
    
    if (knots[i + p] != knots[i]) {
        left = (t - knots[i]) / (knots[i + p] - knots[i]) * basis_function(i, p - 1, t, knots);
    }
    
    if (knots[i + p + 1] != knots[i + 1]) {
        right = (knots[i + p + 1] - t) / (knots[i + p + 1] - knots[i + 1]) * basis_function(i + 1, p - 1, t, knots);
    }
    
    return left + right;
}

// Tính di?m trên B-spline curve
Position3D evaluate_bspline(BSpline* spline, float t, float* knots) {
    Position3D result = {0.0f, 0.0f, 0.0f};
    
    for (int i = 0; i < spline->num_points; i++) {
        float basis = basis_function(i, spline->degree, t, knots);
        result.x += basis * spline->control_points[i].x;
        result.y += basis * spline->control_points[i].y;
        result.z += basis * spline->control_points[i].z;
    }
    
    return result;
}

// T?o B-spline t? path points
void create_bspline_from_path(float (*path)[3], int path_size, BSpline* spline) {
    spline->degree = 3;  // Cubic B-spline
    spline->num_points = path_size;
    
    // Copy control points
    for (int i = 0; i < path_size; i++) {
        spline->control_points[i].x = path[i][0];
        spline->control_points[i].y = path[i][1];
        spline->control_points[i].z = path[i][2];
    }
}

// FOLLOW function s? d?ng B-spline
void FOLLOW_BSPLINE() {
    static BSpline spline;
    static float knots[MAX_CONTROL_POINTS + 10];
    static int initialized = 0;
    static float spline_parameter = 0.0f;
    
    EulerAngles target_euler = {-PI, 0.0f, PI/2};
    
    // Kh?i t?o B-spline (ch? làm 1 l?n)
    if (!initialized && path_size > 0) {
				//init_move();
        create_bspline_from_path(path, path_size, &spline);
        calculate_knot_vector(spline.num_points - 1, spline.degree, knots);
        initialized = 1;
        spline_parameter = 0.0f;
				
    }
    
    if (spline_parameter <= 1.0f) {
        // L?y di?m hi?n t?i và di?m ti?p theo trên B-spline
        Position3D current_pos = evaluate_bspline(&spline, spline_parameter, knots);
        
        float dt_spline = 0.01f;  // Bu?c tang parameter
        spline_parameter += dt_spline;
        
        if (spline_parameter > 1.0f) spline_parameter = 1.0f;
        
        Position3D next_pos = evaluate_bspline(&spline, spline_parameter, knots);
        
        // Tính v?n t?c t? s? thay d?i v? trí
        float velocity[3] = {
            (next_pos.x - current_pos.x) / dt_spline,
            (next_pos.y - current_pos.y) / dt_spline,
            (next_pos.z - current_pos.z) / dt_spline
        };
        
        // Th?c hi?n inverse kinematics và t?o trajectory
        JointAngles current_joints;
        if (inverse_kinematics_6dof(&current_pos, &target_euler, &current_joints)) {
            // T?o short trajectory segment
            int numpoints = 0;
            float T = 0.1f;  // 100ms segment
            
            if (move_l_smooth(&current_joints, &next_pos, &target_euler, 
                             velocity, velocity, T, &numpoints)) {
                execute_trajectory_bresenham(numpoints, 1500.0f, 
                    calculate_distance(&current_pos, &next_pos));
            }
            
            JointAngles final_joints;
            for (int i = 0; i < DOF; i++) {
                final_joints.q[i] = qtraj[i][numpoints - 1];
            }
            update_previous_joint_angles(&final_joints);
        }
    }
    
    // Reset khi hoàn thành
    if (spline_parameter >= 1.0f) {
        initialized = 0;
        spline_parameter = 0.0f;
    }
}
#endif
// Hàm tính toán trajectory quintic v?i v?n t?c và gia t?c d?u/cu?i
void get_quintic_trajectory_with_accel(float* s0, float* sT, float T, 
                                     float* v0, float* vT, 
                                     float* a0, float* aT, 
                                     QuinticParams* params) {
    float T2 = T * T;
    float T3 = T2 * T;
    float T4 = T3 * T;
    float T5 = T4 * T;
    
    for (int i = 0; i < 3; i++) {
        float delta = sT[i] - s0[i];
        
        // X? lý góc (n?u là góc quay) - wrap angle
        if (fabsf(delta) > PI) {
            delta = delta - copysignf(2 * PI, delta);
        }
        
        // H? s? quintic v?i v?n t?c và gia t?c ban d?u/cu?i
        params->a[i] = (12*delta - 6*T*v0[i] - 6*T*vT[i] + T2*a0[i] - T2*aT[i]) / (2*T5);
        params->b[i] = (-30*delta + 16*T*v0[i] + 14*T*vT[i] - 3*T2*a0[i] + T2*aT[i]) / (2*T4);
        params->c[i] = (20*delta - 12*T*v0[i] - 8*T*vT[i] + 3*T2*a0[i] - T2*aT[i]) / (2*T3);
        params->d[i] = a0[i] / 2;
        params->e[i] = v0[i];
        params->f[i] = s0[i];
    }
}

// Hàm dánh giá trajectory t?i th?i di?m t
void evaluate_quintic_trajectory_with_accel(QuinticParams* params, float t, float* result) {
    float t2 = t * t;
    float t3 = t2 * t;
    float t4 = t3 * t;
    float t5 = t4 * t;
    
    for (int i = 0; i < 3; i++) {
        result[i] = params->a[i]*t5 + params->b[i]*t4 + params->c[i]*t3 + 
                   params->d[i]*t2 + params->e[i]*t + params->f[i];
    }
}

// Hàm tính toán hu?ng và chu?n hóa vector
void calculate_direction(Position3D* p0, Position3D* pT, float* direction, float* distance) {
    float dx = pT->x - p0->x;
    float dy = pT->y - p0->y;
    float dz = pT->z - p0->z;
    
    *distance = sqrtf(dx*dx + dy*dy + dz*dz);
    
    if (*distance > 1e-6f) {
        direction[0] = dx / (*distance);
        direction[1] = dy / (*distance);
        direction[2] = dz / (*distance);
    } else {
        direction[0] = direction[1] = direction[2] = 0.0f;
    }
}

// Hàm move_l c?i ti?n v?i di?u khi?n v?n t?c d?u và cu?i
int move_l_with_speed(const JointAngles* q0, const Position3D* target_pos, 
                     const EulerAngles* target_euler, float T, 
                     float speed_start, float speed_end, int* num_points) {
    
    // L?y pose hi?n t?i t? forward kinematics
    Position3D current_pos;
    EulerAngles current_euler;
    forward_kinematics_6dof(q0, &current_pos, &current_euler);
    
    float dt = 0.01f; // 10ms time step
    *num_points = (int)ceilf(T / dt) ;
    
    if (*num_points > MAX_TRAJ_POINTS) {
        *num_points = MAX_TRAJ_POINTS;
    }
    
    // Tính hu?ng chuy?n d?ng
    float direction[3];
    float distance;
    calculate_direction(&current_pos, (Position3D*)target_pos, direction, &distance);
    
    // Tính v?n t?c theo hu?ng
    float v0_pos[3], vT_pos[3];
    for (int i = 0; i < 3; i++) {
        v0_pos[i] = speed_start * direction[i];
        vT_pos[i] = speed_end * direction[i];
    }
    
    // Tính gia t?c ban d?u và cu?i (gi? s? = 0 d? mu?t hon)
    float a0_pos[3] = {0.0f, 0.0f, 0.0f};
    float aT_pos[3] = {0.0f, 0.0f, 0.0f};
    float a0_orient[3] = {0.0f, 0.0f, 0.0f};
    float aT_orient[3] = {0.0f, 0.0f, 0.0f};
    
    // Cho orientation, gi? v?n t?c góc = 0 ? d?u và cu?i d? mu?t hon
    float v0_orient[3] = {0.0f, 0.0f, 0.0f};
    float vT_orient[3] = {0.0f, 0.0f, 0.0f};
    
    // Thi?t l?p trajectory parameters
    float pos_start[3] = {current_pos.x, current_pos.y, current_pos.z};
    float pos_end[3] = {target_pos->x, target_pos->y, target_pos->z};
    float euler_start[3] = {current_euler.roll, current_euler.pitch, current_euler.yaw};
    float euler_end[3] = {target_euler->roll, target_euler->pitch, target_euler->yaw};
    
    QuinticParams pos_params, euler_params;
    get_quintic_trajectory_with_accel(pos_start, pos_end, T, v0_pos, vT_pos, a0_pos, aT_pos, &pos_params);
    get_quintic_trajectory_with_accel(euler_start, euler_end, T, v0_orient, vT_orient, a0_orient, aT_orient, &euler_params);
    
    // T?o trajectory v?i ki?m tra gi?i h?n
    float t = 0.0f;
    for (int i = 0; i < *num_points - 1; i++) {
        float t_normalized = fminf(t / T, 1.0f);  // Ð?m b?o t không vu?t quá 1
        float actual_time = t_normalized * T;
        
        float pos_interp[3], euler_interp[3];
        evaluate_quintic_trajectory_with_accel(&pos_params, actual_time, pos_interp);
        evaluate_quintic_trajectory_with_accel(&euler_params, actual_time, euler_interp);
        
        Position3D pos = {pos_interp[0], pos_interp[1], pos_interp[2]};
        EulerAngles euler = {euler_interp[0], euler_interp[1], euler_interp[2]};
        JointAngles q;
        
        if (inverse_kinematics_6dof(&pos, &euler, &q)) {
            // Ki?m tra tính h?p l? c?a c?u hình kh?p
            int valid = 1;
            for (int j = 0; j < DOF; j++) {
                if (isnan(q.q[j]) || isinf(q.q[j])) {
                    valid = 0;
                    break;
                }
            }
            
            if (valid) {
                for (int j = 0; j < DOF; j++) {
                    qtraj[j][i] = q.q[j];
                }
            } else {
                // N?u không h?p l?, s? d?ng n?i suy tuy?n tính trong joint space
                JointAngles q_target;
                inverse_kinematics_6dof(target_pos, target_euler, &q_target);
                for (int j = 0; j < DOF; j++) {
                    qtraj[j][i] = q0->q[j] + t_normalized * (q_target.q[j] - q0->q[j]);
                }
            }
        }
        
        t += dt;
    }
    
//    // Ði?m cu?i chính xác tuy?t d?i
//    JointAngles q_final;
//    if (inverse_kinematics_6dof(target_pos, target_euler, &q_final)) {
//        for (int j = 0; j < DOF; j++) {
//            qtraj[j][*num_points - 1] = q_final.q[j];
//        }
//    }
    
    return 1;
}

// Hàm FOLLOW c?i ti?n v?i tính toán v?n t?c t?i uu
void FOLLOW_ENHANCED() {
    JointAngles current_joints;
    Position3D current_pos, target_pos;
    EulerAngles target_euler = {-PI, 0.0f, PI/2};
    
    if (path_index < path_size - 1) {
//        if (path_index == 0) {
//            // Ði d?n c?u hình ban d?u
//            init_move();
//        }
        
        xyz_copy(&current_pos, path[path_index]);
        inverse_kinematics_6dof(&current_pos, &target_euler, &current_joints);
        
        xyz_copy(&target_pos, path[path_index + 1]);
        
        // Tính toán kho?ng cách và th?i gian
        float diffx = target_pos.x - current_pos.x;
        float diffy = target_pos.y - current_pos.y;
        float diffz = target_pos.z - current_pos.z;
        float distance = sqrtf(diffx*diffx + diffy*diffy + diffz*diffz);
        
        // Tính toán v?n t?c d?a trên lo?i chuy?n d?ng
        float T, feed_rate, speed_start, speed_end;
        
//        if (path_index == c_pick) {
//            T = distance * 30;
//            feed_rate = 2000;
//            speed_start = 0.0f;  // B?t d?u ch?m khi pick
//            speed_end = 0.05f;   // K?t thúc ch?m khi pick
//        } else {
            T = distance * 40;
            feed_rate = 500;
            
            // Tình toán v?n t?c t?i uu d?a trên v? trí trong path
            float max_speed = 0.3f;
            float smoothness_factor = 0.7f;
            
            // V?n t?c d?u
            if (path_index == 0) {
                speed_start = 0.0f;  // B?t d?u t? ngh?
            } else {
                speed_start = fminf(distance / T, max_speed) * smoothness_factor;
            }
            
            // V?n t?c cu?i
            if (path_index == path_size - 2) {
                speed_end = 0.0f;  // K?t thúc ? ngh?
            } else {
                // Tính v?n t?c d?a trên do?n ti?p theo
                float next_diffx = path[path_index + 2][0] - target_pos.x;
                float next_diffy = path[path_index + 2][1] - target_pos.y;
                float next_diffz = path[path_index + 2][2] - target_pos.z;
                float next_distance = sqrtf(next_diffx*next_diffx + next_diffy*next_diffy + next_diffz*next_diffz);
                float next_T = next_distance * 5;
                
                speed_end = fminf(next_distance / next_T, max_speed) * smoothness_factor;
            }
        //}
        
        int numpoints = 0;
        if (move_l_with_speed(&current_joints, &target_pos, &target_euler, T, speed_start, speed_end, &numpoints)) {
            execute_trajectory_bresenham(numpoints, feed_rate, distance);
        }
        
        // C?p nh?t joint angles cu?i
        JointAngles final_joints;
        for (int i = 0; i < DOF; i++) {
            final_joints.q[i] = qtraj[i][numpoints - 1];
        }
        update_previous_joint_angles(&final_joints);
        path_index++;
    }
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);
	if((path_index == c_pick && c_pick!=0)) return;
	if(HAL_GPIO_ReadPin(DETECT_GPIO_Port, DETECT_Pin) == GPIO_PIN_RESET) {
            uint32_t current_time = HAL_GetTick();
            if((current_time - last_interrupt_time) > DEBOUNCE_TIME) {
                detect_flag = 1;
								//turn_motor(OFF);
								GPIOB->ODR |= Motor_Enable_Pin;
                last_interrupt_time = current_time;
							
            }
        }
  /* NOTE: This function Should not be modified, when the callback is needed,
           the HAL_GPIO_EXTI_Callback could be implemented in the user file
   */
}
// Tính toán coefficients cho cubic spline
void calculate_spline_coefficients(float* points, float* a, float* b, float* c, float* d, int n) {
    if (n < 2) return;
    
    float* h = (float*)malloc((n-1) * sizeof(float));
    float* alpha = (float*)malloc((n-1) * sizeof(float));
    float* l = (float*)malloc(n * sizeof(float));
    float* mu = (float*)malloc(n * sizeof(float));
    float* z = (float*)malloc(n * sizeof(float));
    
    // Calculate h values
    for (int i = 0; i < n-1; i++) {
        h[i] = 1.0f; // Assuming uniform spacing, adjust if needed
    }
    
    // Calculate alpha values
    for (int i = 1; i < n-1; i++) {
        alpha[i] = (3.0f/h[i]) * (points[i+1] - points[i]) - 
                   (3.0f/h[i-1]) * (points[i] - points[i-1]);
    }
    
    // Solve tridiagonal system
    l[0] = 1.0f;
    mu[0] = 0.0f;
    z[0] = 0.0f;
    
    for (int i = 1; i < n-1; i++) {
        l[i] = 2.0f * (h[i-1] + h[i]) - h[i-1] * mu[i-1];
        mu[i] = h[i] / l[i];
        z[i] = (alpha[i] - h[i-1] * z[i-1]) / l[i];
    }
    
    l[n-1] = 1.0f;
    z[n-1] = 0.0f;
    c[n-1] = 0.0f;
    
    // Back substitution
    for (int j = n-2; j >= 0; j--) {
        c[j] = z[j] - mu[j] * c[j+1];
        b[j] = (points[j+1] - points[j])/h[j] - h[j] * (c[j+1] + 2.0f * c[j])/3.0f;
        d[j] = (c[j+1] - c[j])/(3.0f * h[j]);
        a[j] = points[j];
    }
    
    free(h);
    free(alpha);
    free(l);
    free(mu);
    free(z);
}

// Ðánh giá spline t?i di?m t
float evaluate_spline(float* a, float* b, float* c, float* d, int n, float t) {
    if (n < 2) return 0.0f;
    
    // Find interval
    int i = (int)floor(t);
    if (i >= n-1) i = n-2;
    if (i < 0) i = 0;
    
    float dt = t - i;
    return a[i] + b[i]*dt + c[i]*dt*dt + d[i]*dt*dt*dt;
}

// Tính v?n t?c t? spline (d?o hàm b?c nh?t)
float evaluate_spline_velocity(float* b, float* c, float* d, int n, float t) {
    if (n < 2) return 0.0f;
    
    int i = (int)floor(t);
    if (i >= n-1) i = n-2;
    if (i < 0) i = 0;
    
    float dt = t - i;
    return b[i] + 2.0f*c[i]*dt + 3.0f*d[i]*dt*dt;
}

// Hàm tính d? dài cung (arc length) cho velocity planning
float calculate_arc_length(CubicSpline* spline, float t_start, float t_end, int segments) {
    float length = 0.0f;
    float dt = (t_end - t_start) / segments;
    
    for (int i = 0; i < segments; i++) {
        float t1 = t_start + i * dt;
        float t2 = t_start + (i + 1) * dt;
        
        // Sample points for arc length calculation
        float x1 = evaluate_spline(spline->a, spline->b, spline->c, spline->d, spline->n, t1);
        float y1 = evaluate_spline(spline->a + spline->n, spline->b + spline->n, 
                                  spline->c + spline->n, spline->d + spline->n, spline->n, t1);
        float z1 = evaluate_spline(spline->a + 2*spline->n, spline->b + 2*spline->n, 
                                  spline->c + 2*spline->n, spline->d + 2*spline->n, spline->n, t1);
        
        float x2 = evaluate_spline(spline->a, spline->b, spline->c, spline->d, spline->n, t2);
        float y2 = evaluate_spline(spline->a + spline->n, spline->b + spline->n, 
                                  spline->c + spline->n, spline->d + spline->n, spline->n, t2);
        float z2 = evaluate_spline(spline->a + 2*spline->n, spline->b + 2*spline->n, 
                                  spline->c + 2*spline->n, spline->d + 2*spline->n, spline->n, t2);
        
        float dx = x2 - x1;
        float dy = y2 - y1;
        float dz = z2 - z1;
        length += sqrtf(dx*dx + dy*dy + dz*dz);
    }
    
    return length;
}

// Hàm chính t?o qu? d?o mu?t
int generate_smooth_trajectory(float waypoints[][3], int num_waypoints, 
                              float feedrate_mm_per_min, float max_acceleration,
                              int output_segments) {
    
    if (num_waypoints < 2 || output_segments > MAX_TRAJ_POINTS) {
        return -1; // Invalid input
    }
    
    // Kh?i t?o spline cho 3 tr?c
    CubicSpline spline;
    spline.n = num_waypoints;
    
    // Allocate memory for spline coefficients (x, y, z coordinates)
    spline.a = (float*)malloc(3 * num_waypoints * sizeof(float));
    spline.b = (float*)malloc(3 * num_waypoints * sizeof(float));
    spline.c = (float*)malloc(3 * num_waypoints * sizeof(float));
    spline.d = (float*)malloc(3 * num_waypoints * sizeof(float));
    
    // Extract coordinates
    float* x_coords = (float*)malloc(num_waypoints * sizeof(float));
    float* y_coords = (float*)malloc(num_waypoints * sizeof(float));
    float* z_coords = (float*)malloc(num_waypoints * sizeof(float));
    
    for (int i = 0; i < num_waypoints; i++) {
        x_coords[i] = waypoints[i][0];
        y_coords[i] = waypoints[i][1];
        z_coords[i] = waypoints[i][2];
    }
    
    // Calculate spline coefficients for each axis
    calculate_spline_coefficients(x_coords, spline.a, spline.b, spline.c, spline.d, num_waypoints);
    calculate_spline_coefficients(y_coords, spline.a + num_waypoints, 
                                 spline.b + num_waypoints, spline.c + num_waypoints, 
                                 spline.d + num_waypoints, num_waypoints);
    calculate_spline_coefficients(z_coords, spline.a + 2*num_waypoints, 
                                 spline.b + 2*num_waypoints, spline.c + 2*num_waypoints, 
                                 spline.d + 2*num_waypoints, num_waypoints);
    
    // Generate velocity profile v?i S-curve acceleration
    float total_distance = 0.0f;
    for (int i = 0; i < num_waypoints - 1; i++) {
        float dx = waypoints[i+1][0] - waypoints[i][0];
        float dy = waypoints[i+1][1] - waypoints[i][1];
        float dz = waypoints[i+1][2] - waypoints[i][2];
        total_distance += sqrtf(dx*dx + dy*dy + dz*dz);
    }
    
    // Calculate time for constant velocity and acceleration phases
    float max_velocity = feedrate_mm_per_min / 60.0f; // Convert to mm/s
    float accel_time = max_velocity / max_acceleration;
    float accel_distance = 0.5f * max_acceleration * accel_time * accel_time;
    
    float total_time;
    if (2 * accel_distance >= total_distance) {
        // Triangular velocity profile
        total_time = 2.0f * sqrtf(total_distance / max_acceleration);
    } else {
        // Trapezoidal velocity profile
        float const_vel_distance = total_distance - 2 * accel_distance;
        total_time = 2 * accel_time + const_vel_distance / max_velocity;
    }
    
    // Generate trajectory points
    for (int i = 0; i < output_segments; i++) {
        float t_param = (float)i / (output_segments - 1) * (num_waypoints - 1);
        float t_time = (float)i / (output_segments - 1) * total_time;
        
        // Calculate current velocity using S-curve profile
        float current_velocity;
        if (t_time <= accel_time) {
            // Acceleration phase
            current_velocity = max_acceleration * t_time;
        } else if (t_time <= total_time - accel_time) {
            // Constant velocity phase
            current_velocity = max_velocity;
        } else {
            // Deceleration phase
            current_velocity = max_velocity - max_acceleration * (t_time - (total_time - accel_time));
        }
        
        // Evaluate spline at parameter t
        Position3D current_point;
        current_point.x = evaluate_spline(spline.a, spline.b, spline.c, spline.d, num_waypoints, t_param);
        current_point.y = evaluate_spline(spline.a + num_waypoints, spline.b + num_waypoints, 
                                         spline.c + num_waypoints, spline.d + num_waypoints, num_waypoints, t_param);
        current_point.z = evaluate_spline(spline.a + 2*num_waypoints, spline.b + 2*num_waypoints, 
                                         spline.c + 2*num_waypoints, spline.d + 2*num_waypoints, num_waypoints, t_param);
        
        // Convert to joint space using inverse kinematics
        EulerAngles orientation = {0, 0, 0}; // Default orientation, adjust as needed
        JointAngles joint_angles;
				inverse_kinematics_6dof(&current_point, &orientation,&joint_angles);
        
        // Store in qtraj
        for (int j = 0; j < DOF; j++) {
            qtraj[j][i] = joint_angles.q[j];
        }
    }
    
    // Cleanup
    free(spline.a);
    free(spline.b);
    free(spline.c);
    free(spline.d);
    free(x_coords);
    free(y_coords);
    free(z_coords);
    
    return output_segments;
}

// Hàm wrapper d? th?c thi qu? d?o mu?t
void execute_smooth_trajectory(float waypoints[][3], int num_waypoints, 
                              float feedrate_mm_per_min, float max_acceleration) {
    
    // Generate smooth trajectory
    int num_segments = generate_smooth_trajectory(waypoints, num_waypoints, 
                                                 feedrate_mm_per_min, max_acceleration, 200);
    
    if (num_segments <= 0) {
        return; // Error in trajectory generation
    }
    
    // Calculate average segment distance for bresenham timing
    float total_distance = 0.0f;
    for (int i = 0; i < num_waypoints - 1; i++) {
        float dx = waypoints[i+1][0] - waypoints[i][0];
        float dy = waypoints[i+1][1] - waypoints[i][1];
        float dz = waypoints[i+1][2] - waypoints[i][2];
        total_distance += sqrtf(dx*dx + dy*dy + dz*dz);
    }
    float avg_segment_distance = total_distance / (num_segments - 1);
    
    // Execute trajectory using existing bresenham function
    execute_trajectory_bresenham(num_segments, feedrate_mm_per_min, avg_segment_distance);
}

// Hàm ti?n ích d? t?o qu? d?o v?i t?c d? thích ?ng
void execute_adaptive_trajectory(float waypoints[][3], int num_waypoints, 
                                float base_feedrate, float corner_slowdown_factor) {
    
    if (num_waypoints < 3) {
        // Straight line, use normal trajectory
        execute_smooth_trajectory(waypoints, num_waypoints, base_feedrate, base_feedrate * 0.1f);
        return;
    }
    
    // Analyze corners and adjust feedrate
    float (*adjusted_waypoints)[3] = (float(*)[3])malloc(num_waypoints *3* sizeof(float));
    memcpy(adjusted_waypoints, waypoints, num_waypoints * 3 * sizeof(float));
    
    for (int i = 1; i < num_waypoints - 1; i++) {
        // Calculate corner angle
        Position3D v1 = {waypoints[i][0] - waypoints[i-1][0],
                      waypoints[i][1] - waypoints[i-1][1],
                      waypoints[i][2] - waypoints[i-1][2]};
        Position3D v2 = {waypoints[i+1][0] - waypoints[i][0],
                      waypoints[i+1][1] - waypoints[i][1],
                      waypoints[i+1][2] - waypoints[i][2]};
        
        float len1 = sqrtf(v1.x*v1.x + v1.y*v1.y + v1.z*v1.z);
        float len2 = sqrtf(v2.x*v2.x + v2.y*v2.y + v2.z*v2.z);
        
        if (len1 > 0 && len2 > 0) {
            float dot = (v1.x*v2.x + v1.y*v2.y + v1.z*v2.z) / (len1 * len2);
            float angle = acosf(fmaxf(-1.0f, fminf(1.0f, dot)));
            
            // Adjust feedrate based on corner sharpness
            float corner_factor = 1.0f - (angle / PI) * corner_slowdown_factor;
            float adjusted_feedrate = base_feedrate * fmaxf(0.1f, corner_factor);
            
            // Apply to local section (this is simplified - could be more sophisticated)
            // In practice, you might want to create multiple trajectory segments
        }
    }
    
    execute_smooth_trajectory(adjusted_waypoints, num_waypoints, base_feedrate, base_feedrate * 0.1f);
    
    free(adjusted_waypoints);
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
