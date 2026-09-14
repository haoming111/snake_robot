#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "string.h"
#include "stdbool.h"

motor_t motor[num];

static void dm_motor_init_single(motor_t *single_motor, uint16_t id, uint16_t mst_id)
{
	memset(single_motor, 0, sizeof(*single_motor));

	single_motor->id = id;
	single_motor->mst_id = mst_id;
	single_motor->tmp.read_flag = 1;
	single_motor->ctrl.mode = spd_mode;
	single_motor->ctrl.vel_set = 0.0f;
	single_motor->ctrl.pos_set = 0.0f;
	single_motor->ctrl.tor_set = 0.0f;
	single_motor->ctrl.cur_set = 0.0f;
	single_motor->ctrl.kp_set = 0.0f;
	single_motor->ctrl.kd_set = 0.0f;
	single_motor->tmp.PMAX = 12.5f;
	single_motor->tmp.VMAX = 30.0f;
	single_motor->tmp.TMAX = 10.0f;
}


/**
************************************************************************
************************************************************************
**/
void dm_motor_init(void)
{
    memset(&motor[Motor1], 0, sizeof(motor[Motor1]));    // 初始化Motor1电机结构体

    // 设置Motor1的电机信息
    motor[Motor1].id = 0x01;
    motor[Motor1].mst_id = 0x00;        // 实际没有用上，只做标识作用
    motor[Motor1].tmp.read_flag = 1;
    motor[Motor1].ctrl.mode     = spd_mode;    // 选择位置速度模式
    motor[Motor1].ctrl.vel_set  = 0.0f;        // 设置速度为 2
    motor[Motor1].ctrl.pos_set  = 0.0f;
    motor[Motor1].ctrl.tor_set  = 0.0f;
    motor[Motor1].ctrl.cur_set  = 0.0f;
    motor[Motor1].ctrl.kp_set   = 0.0f;        
    motor[Motor1].ctrl.kd_set   = 0.0f;
    // DM4310的 PMAX VMAX TMAX
    motor[Motor1].tmp.PMAX      = 12.5f;
    motor[Motor1].tmp.VMAX      = 30.0f;
    motor[Motor1].tmp.TMAX      = 10.0f;
    dm_motor_init_single(&motor[Motor2], 0x02, 0x00);
    dm_motor_init_single(&motor[Motor3], 0x03, 0x00);
    dm_motor_init_single(&motor[Motor4], 0x04, 0x00);

}
/**
************************************************************************
* @brief:      	read_all_motor_data: 读取电机的所有寄存器的数据信息
* @param:      	motor_t：电机参数结构体
* @retval:     	void
* @details:    	逐次发送读取命令
************************************************************************
**/
void read_all_motor_data(motor_t *motor)
{
    switch (motor->tmp.read_flag)
    {
		case 1:	 read_motor_data(motor->id, 0);  break; // UV_Value
        case 2:	 read_motor_data(motor->id, 1);  break; // KT_Value
		case 3:  read_motor_data(motor->id, 2);  break; // OT_Value
        case 4:  read_motor_data(motor->id, 3);  break; // OC_Value
		case 5:	 read_motor_data(motor->id, 4);  break; // ACC
        case 6:	 read_motor_data(motor->id, 5);  break; // DEC
		case 7:  read_motor_data(motor->id, 6);  break; // MAX_SPD
        case 8:  read_motor_data(motor->id, 7);  break;// MSC_ID 
		case 9:  read_motor_data(motor->id, 8);  break;// ESC_ID
        case 10: read_motor_data(motor->id, 9);  break;// TIMEOUT 
		case 11: read_motor_data(motor->id, 10); break;// CTRL_MODE 
        case 12: read_motor_data(motor->id, 11); break;// Damp 
		case 13: read_motor_data(motor->id, 12); break;// Inertia
        case 14: read_motor_data(motor->id, 13); break;// Rsv1 
		case 15: read_motor_data(motor->id, 14); break;// sw_ver 
        case 16: read_motor_data(motor->id, 15); break;// Rsv2 
		case 17: read_motor_data(motor->id, 16); break;// NPP 
        case 18: read_motor_data(motor->id, 17); break;// Rs 
		case 19: read_motor_data(motor->id, 18); break;// Ls 
        case 20: read_motor_data(motor->id, 19); break;// Flux 
		case 21: read_motor_data(motor->id, 20); break;// Gr 
        case 22: read_motor_data(motor->id, 21); break;// PMAX 
		case 23: read_motor_data(motor->id, 22); break;// VMAX 
        case 24: read_motor_data(motor->id, 23); break;// TMAX 
		case 25: read_motor_data(motor->id, 24); break;// I_BW 
        case 26: read_motor_data(motor->id, 25); break;// KP_ASR 
		case 27: read_motor_data(motor->id, 26); break;// KI_ASR 
        case 28: read_motor_data(motor->id, 27); break;// KP_APR 
		case 29: read_motor_data(motor->id, 28); break;// KI_APR 
		case 30: read_motor_data(motor->id, 29); break;// OV_Value 
        case 31: read_motor_data(motor->id, 30); break;// GREF 
		case 32: read_motor_data(motor->id, 31); break;// Deta 
        case 33: read_motor_data(motor->id, 32); break;// V_BW 
		case 34: read_motor_data(motor->id, 33); break;// IQ_c1 
        case 35: read_motor_data(motor->id, 34); break;// VL_c1 
		case 36: read_motor_data(motor->id, 35); break;// can_br 
        case 37: read_motor_data(motor->id, 36); break;// sub_ver 
		case 38: read_motor_data(motor->id, 50); break;// u_off 
        case 39: read_motor_data(motor->id, 51); break;// v_off 
		case 40: read_motor_data(motor->id, 52); break;// k1 
        case 41: read_motor_data(motor->id, 53); break;// k2 
		case 42: read_motor_data(motor->id, 54); break;// m_off 
		case 43: read_motor_data(motor->id, 55); break;// dir 
		case 44: read_motor_data(motor->id, 80); break;// pm 
		case 45: read_motor_data(motor->id, 81); break;// xout 
    }
}
/*
 * 电机参数寄存器索引表（read_motor_data 的第二个参数）
 * -------------------------------------------------------------------
 * case值(read_flag) | 索引 | 参数名   | 中文含义
 * ------------------|------|----------|--------------------------------
 *  1                |  0   | UV_Value | 电压值（相电压？）
 *  2                |  1   | KT_Value | 转矩常数
 *  3                |  2   | OT_Value | 过温阈值
 *  4                |  3   | OC_Value | 过流阈值
 *  5                |  4   | ACC      | 加速度
 *  6                |  5   | DEC      | 减速度
 *  7                |  6   | MAX_SPD  | 最大转速
 *  8                |  7   | MSC_ID   | 主从机 ID
 *  9                |  8   | ESC_ID   | 电调 ID
 * 10                |  9   | TIMEOUT  | 超时时间
 * 11                | 10   | CTRL_MODE| 控制模式
 * 12                | 11   | Damp     | 阻尼系数
 * 13                | 12   | Inertia  | 惯量
 * 14                | 13   | Rsv1     | 保留1
 * 15                | 14   | sw_ver   | 软件版本号
 * 16                | 15   | Rsv2     | 保留2
 * 17                | 16   | NPP      | 极对数
 * 18                | 17   | Rs       | 相电阻
 * 19                | 18   | Ls       | 相电感
 * 20                | 19   | Flux     | 磁链
 * 21                | 20   | Gr       | 减速比（齿轮比）
 * 22                | 21   | PMAX     | 最大功率
 * 23                | 22   | VMAX     | 最大电压
 * 24                | 23   | TMAX     | 最高温度
 * 25                | 24   | I_BW     | 电流环带宽
 * 26                | 25   | KP_ASR   | 速度环比例系数
 * 27                | 26   | KI_ASR   | 速度环积分系数
 * 28                | 27   | KP_APR   | 位置环比例系数（推测）
 * 29                | 28   | KI_APR   | 位置环积分系数（推测）
 * 30                | 29   | OV_Value | 过压阈值
 * 31                | 30   | GREF     | 给定参考值
 * 32                | 31   | Deta     | 增量 / Δ值
 * 33                | 32   | V_BW     | 电压环带宽
 * 34                | 33   | IQ_c1    | Q轴电流（即反馈电流）← 读取电流用此值
 * 35                | 34   | VL_c1    | 电压/电感相关（推测）
 * 36                | 35   | can_br   | CAN 波特率
 * 37                | 36   | sub_ver  | 子版本号
 * 38                | 50   | u_off    | U相偏置
 * 39                | 51   | v_off    | V相偏置
 * 40                | 52   | k1       | 系数1
 * 41                | 53   | k2       | 系数2
 * 42                | 54   | m_off    | M相偏置（或其他含义）
 * 43                | 55   | dir      | 旋转方向
 * 44                | 80   | pm       | 永磁体参数
 * 45                | 81   | xout     | 外部输出值
 * -------------------------------------------------------------------
 */

 
/**
************************************************************************
* @brief:      	receive_motor_data: 接收电机返回的数据信息
* @param:      	motor_t：电机参数结构体
* @param:      	data：接收的数据
* @retval:     	void
* @details:    	逐次接收电机回传的参数信息
************************************************************************
**/
void receive_motor_data(motor_t *motor, uint8_t *data)
{
	if(motor->tmp.read_flag == 0)
		return ;
	
	float_type_u y;
	
	if(data[2] == 0x33)
	{
		y.b_val[0] = data[4];
		y.b_val[1] = data[5];
		y.b_val[2] = data[6];
		y.b_val[3] = data[7];
		
		switch(data[3])
		{
			case  0: motor->tmp.UV_Value = y.f_val; motor->tmp.read_flag =  2; break;
			case  1: motor->tmp.KT_Value = y.f_val; motor->tmp.read_flag =  3; break;
			case  2: motor->tmp.OT_Value = y.f_val; motor->tmp.read_flag =  4; break;
			case  3: motor->tmp.OC_Value = y.f_val; motor->tmp.read_flag =  5; break;
			case  4: motor->tmp.ACC 	 = y.f_val; motor->tmp.read_flag =  6; break;
			case  5: motor->tmp.DEC 	 = y.f_val; motor->tmp.read_flag =  7; break;
			case  6: motor->tmp.MAX_SPD  = y.f_val; motor->tmp.read_flag =  8; break;
			case  7: motor->tmp.MST_ID   = y.u_val; motor->tmp.read_flag =  9; break;
			case  8: motor->tmp.ESC_ID   = y.u_val; motor->tmp.read_flag = 10; break;
			case  9: motor->tmp.TIMEOUT  = y.u_val; motor->tmp.read_flag = 11; break;
			case 10: motor->tmp.cmode    = y.u_val; motor->tmp.read_flag = 12; break;
			case 11: motor->tmp.Damp 	 = y.f_val; motor->tmp.read_flag = 13; break;
			case 12: motor->tmp.Inertia  = y.f_val; motor->tmp.read_flag = 14; break;
			case 13: motor->tmp.hw_ver   = y.u_val; motor->tmp.read_flag = 15; break;
			case 14: motor->tmp.sw_ver   = y.u_val; motor->tmp.read_flag = 16; break;
			case 15: motor->tmp.SN 	  	 = y.u_val; motor->tmp.read_flag = 17; break;
			case 16: motor->tmp.NPP 	 = y.u_val; motor->tmp.read_flag = 18; break;
			case 17: motor->tmp.Rs 	  	 = y.f_val; motor->tmp.read_flag = 19; break;
			case 18: motor->tmp.Ls 	  	 = y.f_val; motor->tmp.read_flag = 20; break;
			case 19: motor->tmp.Flux 	 = y.f_val; motor->tmp.read_flag = 21; break;
			case 20: motor->tmp.Gr 	  	 = y.f_val; motor->tmp.read_flag = 22; break;
			case 21: motor->tmp.PMAX 	 = y.f_val; motor->tmp.read_flag = 23; break;
			case 22: motor->tmp.VMAX 	 = y.f_val; motor->tmp.read_flag = 24; break;
			case 23: motor->tmp.TMAX 	 = y.f_val; motor->tmp.read_flag = 25; break;
			case 24: motor->tmp.I_BW 	 = y.f_val; motor->tmp.read_flag = 26; break;
			case 25: motor->tmp.KP_ASR   = y.f_val; motor->tmp.read_flag = 27; break;
			case 26: motor->tmp.KI_ASR   = y.f_val; motor->tmp.read_flag = 28; break;
			case 27: motor->tmp.KP_APR   = y.f_val; motor->tmp.read_flag = 29; break;
			case 28: motor->tmp.KI_APR   = y.f_val; motor->tmp.read_flag = 30; break;
			case 29: motor->tmp.OV_Value = y.f_val; motor->tmp.read_flag = 31; break;
			case 30: motor->tmp.GREF 	 = y.f_val; motor->tmp.read_flag = 32; break;
			case 31: motor->tmp.Deta 	 = y.f_val; motor->tmp.read_flag = 33; break;
			case 32: motor->tmp.V_BW 	 = y.f_val; motor->tmp.read_flag = 34; break;
			case 33: motor->tmp.IQ_cl 	 = y.f_val; motor->tmp.read_flag = 35; break;
			case 34: motor->tmp.VL_cl 	 = y.f_val; motor->tmp.read_flag = 36; break;
			case 35: motor->tmp.can_br   = y.u_val; motor->tmp.read_flag = 37; break;
			case 36: motor->tmp.sub_ver  = y.u_val; motor->tmp.read_flag = 38; break;
			case 50: motor->tmp.u_off 	 = y.f_val; motor->tmp.read_flag = 39; break;
			case 51: motor->tmp.v_off 	 = y.f_val; motor->tmp.read_flag = 40; break;
			case 52: motor->tmp.k1 		 = y.f_val; motor->tmp.read_flag = 41; break;
			case 53: motor->tmp.k2		 = y.f_val; motor->tmp.read_flag = 42; break;
			case 54: motor->tmp.m_off 	 = y.f_val; motor->tmp.read_flag = 43; break;
			case 55: motor->tmp.dir 	 = y.f_val; motor->tmp.read_flag = 44; break;
			case 80: motor->tmp.p_m 	 = y.f_val; motor->tmp.read_flag = 45; break;
			case 81: motor->tmp.x_out 	 = y.f_val; motor->tmp.read_flag = 0 ; break;
		}
	}
}

/**
************************************************************************
* @brief:      	fdcan1_rx_callback: CAN1接收回调函数
* @param:      	void
* @retval:     	void
* @details:    	处理CAN1接收中断回调，根据接收到的ID和数据，执行相应的处理。
*               当接收到ID为0时，调用dm4310_fbdata函数更新Motor的反馈数据。
************************************************************************
**/
// 接收中断回调 处理电机回传的信息，默认master id为0，所以这里 rec_id = 0
void can1_rx_callback(void)
{
    uint16_t rec_id;
    uint8_t rx_data[8] = {0};
    uint8_t motor_feedback_id;

    canx_receive(&hcan1, &rec_id, rx_data);

    if (rec_id != 0x00)
    {
        return;
    }

    motor_feedback_id = rx_data[0] & 0x0F;
    switch (motor_feedback_id)
    {
        case 0x01: dm_motor_fbdata(&motor[Motor1], rx_data); receive_motor_data(&motor[Motor1], rx_data); break;
        case 0x02: dm_motor_fbdata(&motor[Motor2], rx_data); receive_motor_data(&motor[Motor2], rx_data); break;
        case 0x03: dm_motor_fbdata(&motor[Motor3], rx_data); receive_motor_data(&motor[Motor3], rx_data); break;
        case 0x04: dm_motor_fbdata(&motor[Motor4], rx_data); receive_motor_data(&motor[Motor4], rx_data); break;
        default: break;
    }
}
