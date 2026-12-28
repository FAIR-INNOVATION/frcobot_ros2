#ifndef FRROBOT_H_
#define FRROBOT_H_

#ifdef WINDOWS_OPTION
#define FR_LIB_EXPORT __declspec(dllexport)
#else
#define FR_LIB_EXPORT
#endif

#ifdef WIN32
#include <winsock2.h>
#endif // WIN32

#include "robot_types.h"
#include <iostream>
#include <list>
#include <vector>
#include <memory>
#include <mutex>

class FRTCPClientBase;
class FRUDPClientBase;
class FRCNDEClient;

class FR_LIB_EXPORT FRRobot
{
public:
	/**
	 * @brief 机器人接口类构造函数
	 * @param [in] _TLSEnable 机器人SDK集成指令协议通讯加密使能
	 */
	FRRobot(bool _TLSEnable = false);

	/**
	 * @brief  与机器人控制器建立通讯
	 * @param  [in] ip  控制器IP地址，出场默认为192.168.58.2
	 * @return 错误码
	 */
	errno_t RPC(const char *ip);

	/**
	 * @brief  与机器人控制器关闭通讯
	 * @return 错误码
	 */
	errno_t CloseRPC();

	/**
	 * @brief  查询SDK版本号
	 * @param  [out] version   SDK版本号
	 * @return  错误码
	 */
	errno_t GetSDKVersion(char *version);

	/**
	 * @brief  获取控制器IP
	 * @param  [out] ip  控制器IP
	 * @return  错误码
	 */
	errno_t GetControllerIP(char *ip);

	/**
	 * @brief  控制机器人进入或退出拖动示教模式
	 * @param  [in] state 0-退出拖动示教模式，1-进入拖动示教模式
	 * @return  错误码
	 */
	errno_t DragTeachSwitch(uint8_t state);

	/**
	 * @brief  查询机器人是否处于拖动示教模式
	 * @param  [out] state 0-非拖动示教模式，1-拖动示教模式
	 * @return  错误码
	 */
	errno_t IsInDragTeach(uint8_t *state);

	/**
	 * @brief  控制机器人上使能或下使能，机器人上电后默认自动上使能
	 * @param  [in] state  0-下使能，1-上使能
	 * @return  错误码
	 */
	errno_t RobotEnable(uint8_t state);

	/**
	 * @brief 控制机器人手自动模式切换
	 * @param [in] mode 0-自动模式，1-手动模式
	 * @return 错误码
	 */
	errno_t Mode(int mode);

	/**
	 * @brief  jog点动
	 * @param  [in]  ref 0-关节点动，2-基坐标系下点动，4-工具坐标系下点动，8-工件坐标系下点动
	 * @param  [in]  nb 1-关节1(或x轴)，2-关节2(或y轴)，3-关节3(或z轴)，4-关节4(或绕x轴旋转)，5-关节5(或绕y轴旋转)，6-关节6(或绕z轴旋转)
	 * @param  [in]  dir 0-负方向，1-正方向
	 * @param  [in]  vel 速度百分比，[0~100]
	 * @param  [in]  acc 加速度百分比， [0~100]
	 * @param  [in]  max_dis 单次点动最大角度，单位[°]或距离，单位[mm]
	 * @return  错误码
	 */
	errno_t StartJOG(uint8_t ref, uint8_t nb, uint8_t dir, float vel, float acc, float max_dis);

	/**
	 * @brief  jog点动减速停止
	 * @param  [in]  ref  1-关节点动停止，3-基坐标系下点动停止，5-工具坐标系下点动停止，9-工件坐标系下点动停止
	 * @return  错误码
	 */
	errno_t StopJOG(uint8_t ref);

	/**
	 * @brief jog点动立即停止
	 * @return  错误码
	 */
	errno_t ImmStopJOG();

	/**
	 * @brief  关节空间运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] blendT [-1.0]-运动到位(阻塞)，[0~500.0]-平滑时间(非阻塞)，单位ms
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	errno_t MoveJ(JointPos *joint_pos, DescPose *desc_pos, int tool, int user, float vel, float acc, float ovl, ExaxisPos *epos, float blendT, uint8_t offset_flag, DescPose *offset_pos);

	/**
	 * @brief  关节空间运动(重载函数 不需要输入笛卡尔位置)
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] blendT [-1.0]-运动到位(阻塞)，[0~500.0]-平滑时间(非阻塞)，单位ms
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	errno_t MoveJ(JointPos* joint_pos, int tool, int user, float vel, float acc, float ovl, ExaxisPos* epos, float blendT, uint8_t offset_flag, DescPose* offset_pos);

	/**
	 * @brief 笛卡尔空间直线运动(重载函数1 增加blendMode)
	 * @param [in] joint_pos 目标关节位置,单位deg
	 * @param [in] desc_pos 目标笛卡尔位姿
	 * @param [in] tool 工具坐标号，范围[0~14]
	 * @param [in] user 工件坐标号，范围[0~14]
	 * @param [in] vel 速度百分比，范围[0~100]
	 * @param [in] acc 加速度百分比，范围[0~100],暂不开放
	 * @param [in] ovl 速度缩放因子[0~100]/物理速度(mm/s)
	 * @param [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param [in] blendMode 过渡方式；0-内切过渡；1-角点过渡
	 * @param [in] epos 扩展轴位置，单位mm
	 * @param [in] search 0-不焊丝寻位，1-焊丝寻位
	 * @param [in] offset_flag 0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param [in] offset_pos 位姿偏移量
	 * @param [in] oacc 加速度缩放因子[0-100]/物理加速度(mm/s2)
	 * @param [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @param [in] overSpeedStrategy 超速处理策略，1-标准；2-超速时报错停止；3-自适应降速，默认为0
     * @param [in] speedPercent 允许降速阈值百分比[0-100]，默认10%
	 * @return 错误码
	 */
	errno_t MoveL(JointPos *joint_pos, DescPose *desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, int blendMode, ExaxisPos *epos, uint8_t search, uint8_t offset_flag, DescPose *offset_pos, float oacc = 100.0, int velAccParamMode = 0, int overSpeedStrategy = 0, int speedPercent = 10);

	/**
	 * @brief  笛卡尔空间直线运动(重载函数2 不需要输入关节位置)
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子[0~100]/物理速度(mm/s)
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] blendMode 过渡方式；0-内切过渡；1-角点过渡
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] search  0-不焊丝寻位，1-焊丝寻位
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @param  [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @param  [in] overSpeedStrategy  超速处理策略，1-标准；2-超速时报错停止；3-自适应降速，默认为0
	 * @param  [in] speedPercent  允许降速阈值百分比[0-100]，默认10%
	 * @return  错误码
	 */
	errno_t MoveL(DescPose* desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, int blendMode, ExaxisPos* epos, uint8_t search, uint8_t offset_flag, DescPose* offset_pos, int config = -1, int velAccParamMode = 0, int overSpeedStrategy = 0, int speedPercent = 10);


	/**
	 * @brief  笛卡尔空间直线运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] search  0-不焊丝寻位，1-焊丝寻位
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] overSpeedStrategy  超速处理策略，1-标准；2-超速时报错停止；3-自适应降速，默认为0
	 * @param  [in] speedPercent  允许降速阈值百分比[0-100]，默认10%
	 * @return  错误码
	 */
	errno_t MoveL(JointPos* joint_pos, DescPose* desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, ExaxisPos* epos, uint8_t search, uint8_t offset_flag, DescPose* offset_pos, int overSpeedStrategy = 0, int speedPercent = 10);
	
	/**
	 * @brief  笛卡尔空间圆弧运动
	 * @param  [in] joint_pos_p  路径点关节位置,单位deg
	 * @param  [in] desc_pos_p   路径点笛卡尔位姿
	 * @param  [in] ptool  工具坐标号，范围[0~14]
	 * @param  [in] puser  工件坐标号，范围[0~14]
	 * @param  [in] pvel  速度百分比，范围[0~100]
	 * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_p  扩展轴位置，单位mm
	 * @param  [in] poffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_p  位姿偏移量
	 * @param  [in] joint_pos_t  目标点关节位置,单位deg
	 * @param  [in] desc_pos_t   目标点笛卡尔位姿
	 * @param  [in] ttool  工具坐标号，范围[0~14]
	 * @param  [in] tuser  工件坐标号，范围[0~14]
	 * @param  [in] tvel  速度百分比，范围[0~100]
	 * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_t  扩展轴位置，单位mm
	 * @param  [in] toffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_t  位姿偏移量
	 * @param  [in] ovl  速度缩放因子[0~100]/物理速度(mm/s)
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] oacc 加速度缩放因子[0-100]/物理加速度(mm/s2)
	 * @param  [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @return  错误码
	 */
	errno_t MoveC(JointPos *joint_pos_p, DescPose *desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos *epos_p, uint8_t poffset_flag, DescPose *offset_pos_p, JointPos *joint_pos_t, DescPose *desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos *epos_t, uint8_t toffset_flag, DescPose *offset_pos_t, float ovl, float blendR, float oacc = 100.0, int velAccParamMode = 0);

	/**
	 * @brief  笛卡尔空间圆弧运动 (重载函数1 不需要输入关节位置)
	 * @param  [in] desc_pos_p   路径点笛卡尔位姿
	 * @param  [in] ptool  工具坐标号，范围[0~14]
	 * @param  [in] puser  工件坐标号，范围[0~14]
	 * @param  [in] pvel  速度百分比，范围[0~100]
	 * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_p  扩展轴位置，单位mm
	 * @param  [in] poffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_p  位姿偏移量
	 * @param  [in] desc_pos_t   目标点笛卡尔位姿
	 * @param  [in] ttool  工具坐标号，范围[0~14]
	 * @param  [in] tuser  工件坐标号，范围[0~14]
	 * @param  [in] tvel  速度百分比，范围[0~100]
	 * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_t  扩展轴位置，单位mm
	 * @param  [in] toffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_t  位姿偏移量
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @param  [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @return  错误码
	 */
	errno_t MoveC(DescPose* desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos* epos_p, uint8_t poffset_flag, DescPose* offset_pos_p, DescPose* desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos* epos_t, uint8_t toffset_flag, DescPose* offset_pos_t, float ovl, float blendR, int config = -1, int velAccParamMode = 0);

	/**
	 * @brief  笛卡尔空间整圆运动
	 * @param  [in] joint_pos_p  路径点1关节位置,单位deg
	 * @param  [in] desc_pos_p   路径点1笛卡尔位姿
	 * @param  [in] ptool  工具坐标号，范围[0~14]
	 * @param  [in] puser  工件坐标号，范围[0~14]
	 * @param  [in] pvel  速度百分比，范围[0~100]
	 * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_p  扩展轴位置，单位mm
	 * @param  [in] joint_pos_t  路径点2关节位置,单位deg
	 * @param  [in] desc_pos_t   路径点2笛卡尔位姿
	 * @param  [in] ttool  工具坐标号，范围[0~14]
	 * @param  [in] tuser  工件坐标号，范围[0~14]
	 * @param  [in] tvel  速度百分比，范围[0~100]
	 * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_t  扩展轴位置，单位mm
	 * @param  [in] ovl  速度缩放因子[0~100]/物理速度(mm/s)
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] oacc 加速度缩放因子[0-100]/物理加速度(mm/s2)
	 * @param  [in] blendR -1：阻塞；0~1000：平滑半径
	 * @param  [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @return  错误码
	 */
	errno_t Circle(JointPos* joint_pos_p, DescPose* desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos* epos_p, JointPos* joint_pos_t, DescPose* desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos* epos_t, float ovl, uint8_t offset_flag, DescPose* offset_pos, double oacc = 100.0, double blendR = -1, int velAccParamMode = 0);

	/**
	 * @brief  笛卡尔空间整圆运动 (重载函数1 不需要输入关节位置)
	 * @param  [in] desc_pos_p   路径点1笛卡尔位姿
	 * @param  [in] ptool  工具坐标号，范围[0~14]
	 * @param  [in] puser  工件坐标号，范围[0~14]
	 * @param  [in] pvel  速度百分比，范围[0~100]
	 * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_p  扩展轴位置，单位mm
	 * @param  [in] desc_pos_t   路径点2笛卡尔位姿
	 * @param  [in] ttool  工具坐标号，范围[0~14]
	 * @param  [in] tuser  工件坐标号，范围[0~14]
	 * @param  [in] tvel  速度百分比，范围[0~100]
	 * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_t  扩展轴位置，单位mm
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] oacc 加速度百分比
	 * @param  [in] blendR -1：阻塞；0~1000：平滑半径
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @param  [in] velAccParamMode 速度加速度参数模式；0-百分比；1-物理速度(mm/s)加速度(mm/s2)
	 * @return  错误码
	 */
	errno_t Circle(DescPose* desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos* epos_p, DescPose* desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos* epos_t, float ovl, uint8_t offset_flag, DescPose* offset_pos, double oacc = 100.0, double blendR = -1, int config = -1, int velAccParamMode = 0);

	/**
	 * @brief  笛卡尔空间螺旋线运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] spiral_param  螺旋参数
	 * @return  错误码
	 */
	errno_t NewSpiral(JointPos *joint_pos, DescPose *desc_pos, int tool, int user, float vel, float acc, ExaxisPos *epos, float ovl, uint8_t offset_flag, DescPose *offset_pos, SpiralParam spiral_param);
	
	/**
	 * @brief  笛卡尔空间螺旋线运动 (重载函数1 不需要输入关节位置)
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @param  [in] spiral_param  螺旋参数
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @return  错误码
	 */
	errno_t NewSpiral(DescPose* desc_pos, int tool, int user, float vel, float acc, ExaxisPos* epos, float ovl, uint8_t offset_flag, DescPose* offset_pos, SpiralParam spiral_param, int config = -1);

	/**
	 * @brief 伺服运动开始，配合ServoJ、ServoCart指令使用
	 * @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @param [in] filtertime 滤波时间，单位ms，默认0
     * @param [in] gain位置环增益数组，长度应为6，依次对应J1~J6关节位置环增益；默认值{ -1.0, -1.0, -1.0, -1.0, -1.0, -1.0 }
	 * @return  错误码
	 */
	errno_t ServoMoveStart(int comType = 0, int filtertime = 0, std::vector<double> gain = { -1.0, -1.0, -1.0, -1.0, -1.0, -1.0 });

	/**
	 * @brief 伺服运动结束，配合ServoJ、ServoCart指令使用
	 * @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoMoveEnd(int comType = 0);

	/**
	 * @brief 关节空间伺服模式运动
	 * @param [in] joint_pos 目标关节位置,单位deg
	 * @param [in] axisPos 外部轴位置,单位mm
	 * @param [in] acc 加速度百分比，范围[0~100],暂不开放，默认为0
	 * @param [in] vel 速度百分比，范围[0~100]，暂不开放，默认为0
	 * @param [in] cmdT 指令下发周期，单位s，建议范围[0.001~0.0016]
	 * @param [in] filterT 滤波时间，单位s，暂不开放，默认为0
	 * @param [in] gain 目标位置的比例放大器，暂不开放，默认为0
	 * @param [in] id servoJ指令ID,默认为0
	 * @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoJ(JointPos *joint_pos, ExaxisPos* axisPos, float acc, float vel, float cmdT, float filterT, float gain, int id = 0, int comType = 0);

	/**
	 * @brief 关节空间伺服模式运动(支持多点位一次输入)
	 * @param [in] joint_pos 目标关节位置集合(最多支持10组),单位deg
	 * @param [in] axisPos 外部轴位置,单位mm
	 * @param [in] acc 加速度百分比，范围[0~100],暂不开放，默认为0
	 * @param [in] vel 速度百分比，范围[0~100]，暂不开放，默认为0
	 * @param [in] cmdT 指令下发周期，单位s，建议范围[0.001~0.0016]
	 * @param [in] filterT 滤波时间，单位s，暂不开放，默认为0
	 * @param [in] gain 目标位置的比例放大器，暂不开放，默认为0
	 * @param [out] servoJCmdCount ServoJ指令点位计数[0-10000]
	 * @param [in] id servoJ指令ID,默认为0
	 * @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoJ(std::vector<JointPos> joint_pos, ExaxisPos* axisPos, float acc, float vel, float cmdT, float filterT, float gain, int& servoJCmdCount, int id = 0, int comType = 0);


	/**
	 * @brief 笛卡尔空间伺服模式运动
	 * @param [in] mode 0-绝对运动(基坐标系)，1-增量运动(基坐标系)，2-增量运动(工具坐标系)
	 * @param [in] desc_pos 目标笛卡尔位姿或位姿增量
	 * @param [in] exaxis 扩展轴位置
	 * @param [in] pos_gain 位姿增量比例系数，仅在增量运动下生效，范围[0~1]
	 * @param [in] acc 加速度百分比，范围[0~100],暂不开放，默认为0
	 * @param [in] vel 速度百分比，范围[0~100]，暂不开放，默认为0
	 * @param [in] cmdT 指令下发周期，单位s，建议范围[0.001~0.016]
	 * @param [in] filterT 滤波时间，单位s，暂不开放，默认为0
	 * @param [in] gain 目标位置的比例放大器，暂不开放，默认为0
	 * @return 错误码
	 */
	errno_t ServoCart(int mode, DescPose *desc_pose, ExaxisPos exaxis, float pos_gain[6], float acc, float vel, float cmdT, float filterT, float gain);

	/**
	 * @brief  笛卡尔空间点到点运动
	 * @param  [in]  desc_pos  目标笛卡尔位姿或位姿增量
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendT [-1.0]-运动到位(阻塞)，[0~500.0]-平滑时间(非阻塞)，单位ms
	 * @param  [in] config  关节空间配置，[-1]-参考当前关节位置解算，[0~7]-参考特定关节空间配置解算，默认为-1
	 * @return  错误码
	 */
	errno_t MoveCart(DescPose *desc_pos, int tool, int user, float vel, float acc, float ovl, float blendT, int config);

	/**
	 * @brief  样条运动开始
	 * @return  错误码
	 */
	errno_t SplineStart();

	/**
	 * @brief  关节空间样条运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @return  错误码
	 */
	errno_t SplinePTP(JointPos *joint_pos, DescPose *desc_pos, int tool, int user, float vel, float acc, float ovl);

	/**
	 * @brief  关节空间样条运动 (重载函数1 不需要输入笛卡尔位置)
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @return  错误码
	 */
	errno_t SplinePTP(JointPos* joint_pos, int tool, int user, float vel, float acc, float ovl);

	/**
	 * @brief  样条运动结束
	 * @return  错误码
	 */
	errno_t SplineEnd();

	/**
	 * @brief 新样条运动开始
	 * @param  [in] type   0-圆弧过渡，1-给定点位为路径点
	 * @param  [in] averageTime  全局平均衔接时间(ms)(10 ~  )，默认2000
	 * @return  错误码
	 */
	errno_t NewSplineStart(int type, int averageTime=2000);

	/**
	 * @brief 新样条指令点
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] lastFlag 是否为最后一个点，0-否，1-是
	 * @return  错误码
	 */
	errno_t NewSplinePoint(JointPos *joint_pos, DescPose *desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, int lastFlag);

	/**
	 * @brief 新样条指令点(重载函数1 不需要输入关节位置)
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] lastFlag 是否为最后一个点，0-否，1-是
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @return  错误码
	 */
	errno_t NewSplinePoint(DescPose* desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, int lastFlag, int config = -1);


	/**
	 * @brief 新样条运动结束
	 * @return  错误码
	 */
	errno_t NewSplineEnd();

	/**
	 * @brief 终止运动
	 * @return  错误码
	 */
	errno_t StopMotion();

	/**
	 * @brief 暂停运动
	 * @return  错误码
	 */
	errno_t PauseMotion();

	/**
	 * @brief 恢复运动
	 * @return  错误码
	 */
	errno_t ResumeMotion();

	/**
	 * @brief  点位整体偏移开始
	 * @param  [in]  flag  0-基坐标系下/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	errno_t PointsOffsetEnable(int flag, DescPose *offset_pos);

	/**
	 * @brief  点位整体偏移结束
	 * @return  错误码
	 */
	errno_t PointsOffsetDisable();

	/**
	 * @brief  设置控制箱数字量输出
	 * @param  [in] id  io编号，范围[0~15]
	 * @param  [in] status 0-关，1-开
	 * @param  [in] smooth 0-不平滑， 1-平滑
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @return  错误码
	 */
	errno_t SetDO(int id, uint8_t status, uint8_t smooth, uint8_t block);

	/**
	 * @brief  设置工具数字量输出
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in] status 0-关，1-开
	 * @param  [in] smooth 0-不平滑， 1-平滑
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @return  错误码
	 */
	errno_t SetToolDO(int id, uint8_t status, uint8_t smooth, uint8_t block);

	/**
	 * @brief  设置控制箱模拟量输出
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in] value 电流或电压值百分比，范围[0~100]对应电流值[0~20mA]或电压[0~10V]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @return  错误码
	 */
	errno_t SetAO(int id, float value, uint8_t block);

	/**
	 * @brief  设置工具模拟量输出
	 * @param  [in] id  io编号，范围[0]
	 * @param  [in] value 电流或电压值百分比，范围[0~100]对应电压[0~10V]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @return  错误码
	 */
	errno_t SetToolAO(int id, float value, uint8_t block);

	/**
	 * @brief  获取控制箱数字量输入
	 * @param  [in] id  io编号，范围[0~15]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @param  [out] result  0-低电平，1-高电平
	 * @return  错误码
	 */
	errno_t GetDI(int id, uint8_t block, uint8_t *result);

	/**
	 * @brief  获取工具数字量输入
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @param  [out] result  0-低电平，1-高电平
	 * @return  错误码
	 */
	errno_t GetToolDI(int id, uint8_t block, uint8_t *result);

	/**
	 * @brief 等待控制箱数字量输入
	 * @param  [in] id  io编号，范围[0~15]
	 * @param  [in]  status 0-关，1-开
	 * @param  [in]  max_time  最大等待时间，单位ms
	 * @param  [in]  opt  超时后策略，0-程序停止并提示超时，1-忽略超时提示程序继续执行，2-一直等待
	 * @return  错误码
	 */
	errno_t WaitDI(int id, uint8_t status, int max_time, int opt);

	/**
	 * @brief 等待控制箱多路数字量输入
	 * @param  [in] mode 0-多路与，1-多路或
	 * @param  [in] id  io编号，bit0~bit7对应DI0~DI7，bit8~bit15对应CI0~CI7
	 * @param  [in]  status 0-关，1-开
	 * @param  [in]  max_time  最大等待时间，单位ms
	 * @param  [in]  opt  超时后策略，0-程序停止并提示超时，1-忽略超时提示程序继续执行，2-一直等待
	 * @return  错误码
	 */
	errno_t WaitMultiDI(int mode, int id, uint8_t status, int max_time, int opt);

	/**
	 * @brief 等待工具数字量输入
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in]  status 0-关，1-开
	 * @param  [in]  max_time  最大等待时间，单位ms
	 * @param  [in]  opt  超时后策略，0-程序停止并提示超时，1-忽略超时提示程序继续执行，2-一直等待
	 * @return  错误码
	 */
	errno_t WaitToolDI(int id, uint8_t status, int max_time, int opt);

	/**
	 * @brief  获取控制箱模拟量输入
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @param  [out] result  输入电流或电压值百分比，范围[0~100]对应电流值[0~20mS]或电压[0~10V]
	 * @return  错误码
	 */
	errno_t GetAI(int id, uint8_t block, float *result);

	/**
	 * @brief  获取工具模拟量输入
	 * @param  [in] id  io编号，范围[0]
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @param  [out] result  输入电流或电压值百分比，范围[0~100]对应电压[0~10V]
	 * @return  错误码
	 */
	errno_t GetToolAI(int id, uint8_t block, float *result);

	/**
	 * @brief 获取机器人末端点记录按钮状态
	 * @param [out] state 按钮状态，0-按下，1-松开
	 * @return 错误码
	 */
	errno_t GetAxlePointRecordBtnState(uint8_t *state);

	/**
	 * @brief 获取机器人末端DO输出状态
	 * @param [out] do_state DO输出状态，do0~do1对应bit1~bit2,从bit0开始
	 * @return 错误码
	 */
	errno_t GetToolDO(uint8_t *do_state);

	/**
	 * @brief 获取机器人控制器DO输出状态
	 * @param [out] do_state_h DO输出状态，co0~co7对应bit0~bit7
	 * @param [out] do_state_l DO输出状态，do0~do7对应bit0~bit7
	 * @return 错误码
	 */
	errno_t GetDO(uint8_t *do_state_h, uint8_t *do_state_l);

	/**
	 * @brief 等待控制箱模拟量输入
	 * @param  [in] id  io编号，范围[0~1]
	 * @param  [in]  sign 0-大于，1-小于
	 * @param  [in]  value 输入电流或电压值百分比，范围[0~100]对应电流值[0~20mS]或电压[0~10V]
	 * @param  [in]  max_time  最大等待时间，单位ms
	 * @param  [in]  opt  超时后策略，0-程序停止并提示超时，1-忽略超时提示程序继续执行，2-一直等待
	 * @return  错误码
	 */
	errno_t WaitAI(int id, int sign, float value, int max_time, int opt);

	/**
	 * @brief 等待工具模拟量输入
	 * @param  [in] id  io编号，范围[0]
	 * @param  [in]  sign 0-大于，1-小于
	 * @param  [in]  value 输入电流或电压值百分比，范围[0~100]对应电压[0~10V]
	 * @param  [in]  max_time  最大等待时间，单位ms
	 * @param  [in]  opt  超时后策略，0-程序停止并提示超时，1-忽略超时提示程序继续执行，2-一直等待
	 * @return  错误码
	 */
	errno_t WaitToolAI(int id, int sign, float value, int max_time, int opt);

	/**
	 * @brief 设置控制箱可配置CI端口功能
	 * @param [in] config CI0-CI7功能编码；
	 * 0-无;1-起弧成功;2-焊机准备;3-传送带检测;4-暂停;5-恢复;6-启动;7-停止;
	 * 8-暂停/恢复;9-启动/停止;10-脚踏拖动;11-移至作业原点;12-手自动切换;
	 * 13-焊丝寻位成功;14-运动中断;15-启动主程序;16-启动倒带;17-启动确认;
	 * 18-光电检测信号X;19-光电检测信号Y;20-外部急停输入信号1;21-外部急停输入信号2;
	 * 22-一级缩减模式;23-二级缩减模式;24-三级缩减模式(停止);25-恢复焊接;26-终止焊接;
	 * 27-辅助拖动开启;28-辅助拖动关闭;29-辅助拖动开启/关闭;30-清除所有错误;
	 * 31-手自动切换(高低电平);32-使能;33-去使能;34-使能/去使能(上升下降沿);35-定点跟踪开始/结束
	 * 36-进入安全速度移动;37-电流环拖动锁定;38-力传感器辅助锁定
	 * @return 错误码
	 */
	errno_t SetDIConfig(int config[8]);

	/**
	 * @brief 获取控制箱可配置CI端口功能
	 * @param [in] config CI0-CI7功能编码；
	 * 0-无;1-起弧成功;2-焊机准备;3-传送带检测;4-暂停;5-恢复;6-启动;7-停止;
	 * 8-暂停/恢复;9-启动/停止;10-脚踏拖动;11-移至作业原点;12-手自动切换;
	 * 13-焊丝寻位成功;14-运动中断;15-启动主程序;16-启动倒带;17-启动确认;
	 * 18-光电检测信号X;19-光电检测信号Y;20-外部急停输入信号1;21-外部急停输入信号2;
	 * 22-一级缩减模式;23-二级缩减模式;24-三级缩减模式(停止);25-恢复焊接;26-终止焊接;
	 * 27-辅助拖动开启;28-辅助拖动关闭;29-辅助拖动开启/关闭;30-清除所有错误;
	 * 31-手自动切换(高低电平);32-使能;33-去使能;34-使能/去使能(上升下降沿);35-定点跟踪开始/结束;
	 * 36-进入安全速度移动;37-电流环拖动锁定;38-力传感器辅助锁定
	 * 201-外部急停输入信号1-双通道; 202-外部急停输入信号2-双通道; 203-一级缩减模式-双通道; 
	 * 204-二级缩减模式-双通道; 205-三级缩减模式-双通道; 206-常规停止-双通道; 207-安全墙1-双通道; 208-安全墙2-双通道; 
	 * 209-安全墙3-双通道; 210-安全墙4-双通道; 211-安全墙5-双通道; 212-安全墙6-双通道; 213-安全墙7-双通道;
	 * 214-安全墙8-双通道; 215-安全停止重置-双通道;
	 * @return 错误码
	 */
	errno_t GetDIConfig(int config[8]);

	/**
	 * @brief 设置可配置CO端口功能
	 * @param [out] config CO0-CO7功能编码；
	 * 0-无;1-机器人报错;2-机器人运动中;3-喷涂启停;4-喷涂清枪;5-送气信号;6-起弧信号;7-点动送丝;
     * 8-反向送丝;9-JOB输入口1;10-JOB输入口2;11-JOB输入口3;12-传送带启停控制;13-机器人暂停中;14-到达作业原点;
     * 15-到达干涉区;16-焊丝寻位启停控制;17-机器人启动完成;18-程序启动停止;19-自动手动模式;20-急停输出信号1-安全;
     * 21-急停输出信号2-安全;22-LUA脚本程序运行停止;23-安全状态输出-安全;24-保护性停止状态输出-安全;
     * 25-机器人运动中-安全;26-机器人缩减模式-安全;27-机器人非缩减模式-安全;28-机器人非停止;29-机器人报错-指令点错误;
     * 30-机器人报错-驱动器错误;31-机器人报错-超出软限位错误;32-机器人报错-碰撞错误;33-机器人报错-活动从站数量错误;
     * 34-机器人报错-从站错误;35-机器人报错-IO错误;36-机器人报错-夹爪错误;37-机器人报错-文件错误;38-机器人报错-奇异位姿错误;
     * 39-机器人报错-驱动器通信错误;40-机器人报错-参数错误;41-机器人报错-外部轴超出软限位错误;42-机器人警告-警告;
     * 43-机器人警告-安全门警告;44-机器人警告-运动警告;45-机器人警告-干涉区警告;46-机器人警告-安全墙警告;
     * 47-使能状态;48-断线自动抬升中;49-立方体1干涉警告;50-立方体2干涉警告;51-立方体3干涉警告;52-立方体4干涉警告;
	 * @return 错误码
	 */
	errno_t SetDOConfig(int config[8]);

	/**
	 * @brief 获取可配置CO端口功能
	 * @param [out] config CO0-CO7功能编码；
	 * 0-无;1-机器人报错;2-机器人运动中;3-喷涂启停;4-喷涂清枪;5-送气信号;6-起弧信号;7-点动送丝;
     * 8-反向送丝;9-JOB输入口1;10-JOB输入口2;11-JOB输入口3;12-传送带启停控制;13-机器人暂停中;14-到达作业原点;
     * 15-到达干涉区;16-焊丝寻位启停控制;17-机器人启动完成;18-程序启动停止;19-自动手动模式;20-急停输出信号1-安全;
     * 21-急停输出信号2-安全;22-LUA脚本程序运行停止;23-安全状态输出-安全;24-保护性停止状态输出-安全;
     * 25-机器人运动中-安全;26-机器人缩减模式-安全;27-机器人非缩减模式-安全;28-机器人非停止;29-机器人报错-指令点错误;
     * 30-机器人报错-驱动器错误;31-机器人报错-超出软限位错误;32-机器人报错-碰撞错误;33-机器人报错-活动从站数量错误;
     * 34-机器人报错-从站错误;35-机器人报错-IO错误;36-机器人报错-夹爪错误;37-机器人报错-文件错误;38-机器人报错-奇异位姿错误;
     * 39-机器人报错-驱动器通信错误;40-机器人报错-参数错误;41-机器人报错-外部轴超出软限位错误;42-机器人警告-警告;
     * 43-机器人警告-安全门警告;44-机器人警告-运动警告;45-机器人警告-干涉区警告;46-机器人警告-安全墙警告;
     * 47-使能状态;48-断线自动抬升中;49-立方体1干涉警告;50-立方体2干涉警告;51-立方体3干涉警告;52-立方体4干涉警告;
     * 201-急停输出信号1-双通道; 202-急停输出信号2-双通道; 203-安全状态输出-双通道; 204-保护性停止状态输出-双通道; 205-机器人运动中-双通道;
     * 206-机器人缩减模式-双通道; 207-机器人非缩减模式-双通道;
	 * @return 错误码
	 */
	errno_t GetDOConfig(int config[8]);

	/**
	 * @brief 设置末端可配置End-CI端口功能
	 * @param [in] config End CI0-CI1功能编码；
	 * 0-无;1-拖动示教工具开关;2-点记录信号;3-手自动切换（脉冲信号）;4-TPD记录启动/停止;5-暂停运动;
		6-恢复运动;7-启动;8-停止;9-暂停/恢复;10-启动/停止;11-力传感器辅助拖动开启;12-力传感器辅助拖动关闭;
		13-力传感器辅助拖动开启/关闭;14-激光检测信号X;15-激光检测信号Y;16-PTP运动至作业原点;17-运动中断，根据信号停止当前运动;
		18-启动主程序;19-启动倒带;20-启动确认;21-恢复焊接;22-终止焊接;23-清除错误;24-手自动切换（高低电平）
		25-使能;26-去使能;27-使能/去使能;28-激光伺服跟踪启停信号;
	 * @return 错误码
	 */
	errno_t SetToolDIConfig(int config[2]);

	/**
	 * @brief 获取末端可配置End-CI端口功能
	 * @param [out] config End CI0-CI1功能编码；
	 * 0-无;1-拖动示教工具开关;2-点记录信号;3-手自动切换（脉冲信号）;4-TPD记录启动/停止;5-暂停运动;
		6-恢复运动;7-启动;8-停止;9-暂停/恢复;10-启动/停止;11-力传感器辅助拖动开启;12-力传感器辅助拖动关闭;
		13-力传感器辅助拖动开启/关闭;14-激光检测信号X;15-激光检测信号Y;16-PTP运动至作业原点;17-运动中断，根据信号停止当前运动;
		18-启动主程序;19-启动倒带;20-启动确认;21-恢复焊接;22-终止焊接;23-清除错误;24-手自动切换（高低电平）
		25-使能;26-去使能;27-使能/去使能;28-激光伺服跟踪启停信号;
	 * @return 错误码
	 */
	errno_t GetToolDIConfig(int config[2]);

	///**
	// * @brief 设置末端可配置End-DO端口功能
	// * @param [in] config End DO0-DO1功能编码；
	// * @return 错误码
	// */
	//errno_t SetToolDOConfig(int config[2]);

	///**
	// * @brief 获取末端可配置End-DO端口功能
	// * @param [out] config End DO0-DO1功能编码；
	// * @return 错误码
	// */
	//errno_t GetToolDOConfig(int config[2]);

	/**
	 * @brief 设置控制箱可配置CI有效状态
	 * @param [in] config CI0-CI7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t SetDIConfigLevel(int config[8]);

	/**
	 * @brief 获取控制箱可配置CI有效状态
	 * @param [out] config CI0-CI7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t GetDIConfigLevel(int config[8]);

	/**
	 * @brief 设置控制箱可配置CO有效状态
	 * @param [in] config CO0-CO7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t SetDOConfigLevel(int config[8]);

	/**
	 * @brief 获取控制箱可配置CO有效状态
	 * @param [out] config CO0-CO7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t GetDOConfigLevel(int config[8]);

	/**
	 * @brief 设置末端可配置CI有效状态
	 * @param [in] config CI0-CI1端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t SetToolDIConfigLevel(int config[2]);

	/**
	 * @brief 获取末端可配置CI有效状态
	 * @param [out] config CI0-CI1端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t GetToolDIConfigLevel(int config[2]);

	///**
	// * @brief 设置末端可配置CO有效状态
	// * @param [in] config CO0-CO1端口有效状态；0-高电平有效；1-低电平有效
	// * @return 错误码
	// */
	//errno_t SetToolDOConfigLevel(int config[2]);

	///**
	// * @brief 获取末端可配置CO有效状态
	// * @param [out] config CO0-CO7端口有效状态；0-高电平有效；1-低电平有效
	// * @return 错误码
	// */
	//errno_t GetToolDOConfigLevel(int config[2]);

	/**
	 * @brief 设置控制箱标准DI有效状态
	 * @param [in] config DI0-DI7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t SetStandardDILevel(int config[8]);

	/**
	 * @brief 获取控制箱标准DI有效状态
	 * @param [out] config DI0-DI7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t GetStandardDILevel(int config[8]);

	/**
	 * @brief 设置控制箱标准DO有效状态
	 * @param [in] config DO0-DO7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t SetStandardDOLevel(int config[8]);

	/**
	 * @brief 获取控制箱标准DO有效状态
	 * @param [out] config DO0-DO7端口有效状态；0-高电平有效；1-低电平有效
	 * @return 错误码
	 */
	errno_t GetStandardDOLevel(int config[8]);

	/**
	 * @brief 设置全局速度
	 * @param [in] vel 速度百分比，范围[0~100]
	 * @return 错误码
	 */
	errno_t SetSpeed(int vel);

	/**
	 * @brief 即时设置全局速度
	 * @param [in] vel 速度百分比，范围[0~100]
	 * @return 错误码
	 */
	errno_t SetSpeedInstant(int vel);

	/**
	 * @brief  设置系统变量值
	 * @param  [in]  id  变量编号，范围[1~20]
	 * @param  [in]  value 变量值
	 * @return  错误码
	 */
	errno_t SetSysVarValue(int id, float value);

	/**
	 * @brief 设置工具参考点-六点法
	 * @param [in] point_num 点编号,范围[1~6]
	 * @return 错误码
	 */
	errno_t SetToolPoint(int point_num);

	/**
	 * @brief  计算工具坐标系
	 * @param [out] tcp_pose 工具坐标系
	 * @return 错误码
	 */
	errno_t ComputeTool(DescPose *tcp_pose);

	/**
	 * @brief 设置工具参考点-四点法
	 * @param [in] point_num 点编号,范围[1~4]
	 * @return 错误码
	 */
	errno_t SetTcp4RefPoint(int point_num);

	/**
	 * @brief  计算工具坐标系
	 * @param [out] tcp_pose 工具坐标系
	 * @return 错误码
	 */
	errno_t ComputeTcp4(DescPose *tcp_pose);

	/**
	 * @brief  设置工具坐标系
	 * @param  [in] id 坐标系编号，范围[0~14]
	 * @param  [in] coord  工具中心点相对于末端法兰中心位姿
	 * @param  [in] type  0-工具坐标系，1-传感器坐标系
	 * @param  [in] install 安装位置，0-机器人末端，1-机器人外部
	 * @param  [in] toolID 工具ID
	 * @param  [in] loadNum 负载编号
	 * @return  错误码
	 */
	errno_t SetToolCoord(int id, DescPose *coord, int type, int install, int toolID, int loadNum);

	/**
	 * @brief  设置工具坐标系列表
	 * @param  [in] id 坐标系编号，范围[0~14]
	 * @param  [in] coord  工具中心点相对于末端法兰中心位姿
	 * @param  [in] type  0-工具坐标系，1-传感器坐标系
	 * @param  [in] install 安装位置，0-机器人末端，1-机器人外部
	 * @param  [in] loadNum 负载编号
	 * @return  错误码
	 */
	errno_t SetToolList(int id, DescPose *coord, int type, int install, int loadNum);

	/**
	 * @brief 设置外部工具参考点-六点法
	 * @param [in] point_num 点编号,范围[1~4]
	 * @return 错误码
	 */
	errno_t SetExTCPPoint(int point_num);

	/**
	 * @brief  计算外部工具坐标系
	 * @param [out] tcp_pose 外部工具坐标系
	 * @return 错误码
	 */
	errno_t ComputeExTCF(DescPose *tcp_pose);

	/**
	 * @brief  设置外部工具坐标系
	 * @param  [in] id 坐标系编号，20-39对应外部工具坐标系0-19
	 * @param  [in] etcp 基座到外部固定工具TCP位姿
	 * @param  [in] etool 安装在机器人末端的工件坐标系位姿
	 * @return  错误码
	 */
	errno_t SetExToolCoord(int id, DescPose *etcp, DescPose *etool);

	/**
	 * @brief  设置外部工具坐标系列表
	 * @param  [in] id 坐标系编号，20-39对应外部工具坐标系0-19
	 * @param  [in] etcp 基座到外部固定工具TCP位姿
	 * @param  [in] etool 安装在机器人末端的工件坐标系位姿
	 * @return  错误码
	 */
	errno_t SetExToolList(int id, DescPose *etcp, DescPose *etool);

	/**
	 * @brief 设置工件参考点-三点法
	 * @param [in] point_num 点编号,范围[1~3]
	 * @return 错误码
	 */
	errno_t SetWObjCoordPoint(int point_num);

	/**
	 * @brief  计算工件坐标系
	 * @param [in] method 计算方法 0：原点-x轴-z轴  1：原点-x轴-xy平面
	 * @param [in] refFrame 参考坐标系
	 * @param [out] wobj_pose 工件坐标系
	 * @return 错误码
	 */
	errno_t ComputeWObjCoord(int method, int refFrame, DescPose *wobj_pose);

	/**
	 * @brief  设置工件坐标系
	 * @param  [in] id 坐标系编号，范围[0~14]
	 * @param  [in] coord  工件坐标系相对于末端法兰中心位姿
	 * @param  [in] refFrame 参考坐标系
	 * @return  错误码
	 */
	errno_t SetWObjCoord(int id, DescPose *coord, int refFrame);

	/**
	 * @brief  设置工件坐标系列表
	 * @param  [in] id 坐标系编号，范围[0~14]
	 * @param  [in] coord  工件坐标系相对于末端法兰中心位姿
	 * @param  [in] refFrame 参考坐标系
	 * @return  错误码
	 */
	errno_t SetWObjList(int id, DescPose *coord, int refFrame);

	/**
	 * @brief  设置末端负载重量
	 * @param  [in] loadNum 负载编号
	 * @param  [in] weight  负载重量，单位kg
	 * @return  错误码
	 */
	errno_t SetLoadWeight(int loadNum, float weight);

	/**
	 * @brief  设置末端负载质心坐标
	 * @param  [in] coord 质心坐标，单位mm
	 * @return  错误码
	 */
	errno_t SetLoadCoord(DescTran *coord);

	/**
	 * @brief  设置末端负载质心坐标
	 * @param  [in] loadNum 负载编号
	 * @param  [in] coord 质心坐标，单位mm
	 * @return  错误码
	 */
	errno_t SetLoadCoord(int loadNum, DescTran* coord);

	/**
	 * @brief  设置机器人安装方式
	 * @param  [in] install  安装方式，0-正装，1-侧装，2-倒装
	 * @return  错误码
	 */
	errno_t SetRobotInstallPos(uint8_t install);

	/**
	 * @brief  设置机器人安装角度，自由安装
	 * @param  [in] yangle  倾斜角
	 * @param  [in] zangle  旋转角
	 * @return  错误码
	 */
	errno_t SetRobotInstallAngle(double yangle, double zangle);

	/**
	 * @brief  等待指定时间
	 * @param  [in]  t_ms  单位ms
	 * @return  错误码
	 */
	errno_t WaitMs(int t_ms);

	/**
	 * @brief 设置碰撞等级
	 * @param  [in]  mode  0-等级，1-百分比
	 * @param  [in]  level 碰撞阈值，等级对应范围[1-10],百分比对应范围[0~1]
	 * @param  [in]  config 0-不更新配置文件，1-更新配置文件
	 * @return  错误码
	 */
	errno_t SetAnticollision(int mode, float level[6], int config);

	/**
	 * @brief  设置碰撞后策略
	 * @param  [in] strategy  0-报错停止，1-继续运行
	 * @param  [in] safeTime  安全停止时间[1000 - 2000]ms
	 * @param  [in] safeDistance  安全停止距离[1-150]mm
	 * @param  [in] safeVel 安全速度[50-250] mm/s
	 * @param  [in] safetyMargin  j1-j6安全系数[1-10]
	 * @return  错误码
	 */
	errno_t SetCollisionStrategy(int strategy, int safeTime, int safeDistance, int safeVel, int safetyMargin[]);

	/**
	 * @brief  设置正限位
	 * @param  [in] limit 六个关节位置，单位deg
	 * @return  错误码
	 */
	errno_t SetLimitPositive(float limit[6]);

	/**
	 * @brief  设置负限位
	 * @param  [in] limit 六个关节位置，单位deg
	 * @return  错误码
	 */
	errno_t SetLimitNegative(float limit[6]);

	/**
	 * @brief  错误状态清除
	 * @return  错误码
	 */
	errno_t ResetAllError();

	/**
	 * @brief  关节摩擦力补偿开关
	 * @param  [in]  state  0-关，1-开
	 * @return  错误码
	 */
	errno_t FrictionCompensationOnOff(uint8_t state);

	/**
	 * @brief  设置关节摩擦力补偿系数-正装
	 * @param  [in]  coeff 六个关节补偿系数，范围[0~1]
	 * @return  错误码
	 */
	errno_t SetFrictionValue_level(float coeff[6]);

	/**
	 * @brief  设置关节摩擦力补偿系数-侧装
	 * @param  [in]  coeff 六个关节补偿系数，范围[0~1]
	 * @return  错误码
	 */
	errno_t SetFrictionValue_wall(float coeff[6]);

	/**
	 * @brief  设置关节摩擦力补偿系数-倒装
	 * @param  [in]  coeff 六个关节补偿系数，范围[0~1]
	 * @return  错误码
	 */
	errno_t SetFrictionValue_ceiling(float coeff[6]);

	/**
	 * @brief  设置关节摩擦力补偿系数-自由安装
	 * @param  [in]  coeff 六个关节补偿系数，范围[0~1]
	 * @return  错误码
	 */
	errno_t SetFrictionValue_freedom(float coeff[6]);

	/**
	 * @brief  获取机器人安装角度
	 * @param  [out] yangle 倾斜角
	 * @param  [out] zangle 旋转角
	 * @return  错误码
	 */
	errno_t GetRobotInstallAngle(float *yangle, float *zangle);

	/**
	 * @brief  获取系统变量值
	 * @param  [in] id 系统变量编号，范围[1~20]
	 * @param  [out] value  系统变量值
	 * @return  错误码
	 */
	errno_t GetSysVarValue(int id, float *value);

	/**
	 * @brief  获取当前关节位置(角度)
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] jPos 六个关节位置，单位deg
	 * @return  错误码
	 */
	errno_t GetActualJointPosDegree(uint8_t flag, JointPos *jPos);

	/**
	 * @brief  获取关节反馈速度-deg/s
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] speed [x,y,z,rx,ry,rz]速度
	 * @return  错误码
	 */
	errno_t GetActualJointSpeedsDegree(uint8_t flag, float speed[6]);

	/**
	 * @brief  获取关节反馈加速度-deg/s^2
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] acc 六个关节加速度
	 * @return  错误码
	 */
	errno_t GetActualJointAccDegree(uint8_t flag, float acc[6]);

	/**
	 * @brief  获取TCP指令速度
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] tcp_speed 线性速度
	 * @param  [out] ori_speed 姿态速度
	 * @return  错误码
	 */
	errno_t GetTargetTCPCompositeSpeed(uint8_t flag, float *tcp_speed, float *ori_speed);

	/**
	 * @brief  获取TCP反馈速度
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] tcp_speed 线性速度
	 * @param  [out] ori_speed 姿态速度
	 * @return  错误码
	 */
	errno_t GetActualTCPCompositeSpeed(uint8_t flag, float *tcp_speed, float *ori_speed);

	/**
	 * @brief  获取TCP指令速度
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] speed [x,y,z,rx,ry,rz]速度
	 * @return  错误码
	 */
	errno_t GetTargetTCPSpeed(uint8_t flag, float speed[6]);

	/**
	 * @brief  获取TCP反馈速度
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] speed [x,y,z,rx,ry,rz]速度
	 * @return  错误码
	 */
	errno_t GetActualTCPSpeed(uint8_t flag, float speed[6]);

	/**
	 * @brief  获取当前工具位姿
	 * @param  [in] flag  0-阻塞，1-非阻塞
	 * @param  [out] desc_pos  工具位姿
	 * @return  错误码
	 */
	errno_t GetActualTCPPose(uint8_t flag, DescPose *desc_pos);

	/**
	 * @brief  获取当前工具坐标系编号
	 * @param  [in] flag  0-阻塞，1-非阻塞
	 * @param  [out] id  工具坐标系编号
	 * @return  错误码
	 */
	errno_t GetActualTCPNum(uint8_t flag, int *id);

	/**
	 * @brief  获取当前工件坐标系编号
	 * @param  [in] flag  0-阻塞，1-非阻塞
	 * @param  [out] id  工件坐标系编号
	 * @return  错误码
	 */
	errno_t GetActualWObjNum(uint8_t flag, int *id);

	/**
	 * @brief  获取当前末端法兰位姿
	 * @param  [in] flag  0-阻塞，1-非阻塞
	 * @param  [out] desc_pos  法兰位姿
	 * @return  错误码
	 */
	errno_t GetActualToolFlangePose(uint8_t flag, DescPose *desc_pos);

	/**
	 * @brief  逆运动学求解
	 * @param  [in] type 0-绝对位姿(基坐标系)，1-增量位姿(基坐标系)，2-增量位姿(工具坐标系)
	 * @param  [in] desc_pos 笛卡尔位姿
	 * @param  [in] config 关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @param  [out] joint_pos 关节位置
	 * @return  错误码
	 */
	errno_t GetInverseKin(int type, DescPose *desc_pos, int config, JointPos *joint_pos);

	/**
	 * @brief  逆运动学求解，参考指定关节位置求解
	 * @param  [in] type 0-绝对位姿(基坐标系)，1-增量位姿(基坐标系)，2-增量位姿(工具坐标系)
	 * @param  [in] desc_pos 笛卡尔位姿
	 * @param  [in] joint_pos_ref 参考关节位置
	 * @param  [out] joint_pos 关节位置
	 * @return  错误码
	 */
	errno_t GetInverseKinRef(int type, DescPose *desc_pos, JointPos *joint_pos_ref, JointPos *joint_pos);

	/**
	 * @brief  逆运动学求解，参考指定关节位置判断是否有解
	 * @param  [in] posMode 0 绝对位姿，1 相对位姿-基坐标系，2 相对位姿-工具坐标系
	 * @param  [in] desc_pos 笛卡尔位姿
	 * @param  [in] joint_pos_ref 参考关节位置
	 * @param  [out] result 0-无解，1-有解
	 * @return  错误码
	 */
	errno_t GetInverseKinHasSolution(int type, DescPose *desc_pos, JointPos *joint_pos_ref, uint8_t *result);

	/**
	 * @brief 逆运动学求解，笛卡尔空间包含扩展轴位置
	 * @param [in] type 0-绝对位姿(基坐标系)，1-增量位姿(基坐标系)，2-增量位姿(工具坐标系)
	 * @param [in] desc_pos 笛卡尔位姿
	 * @param [in] exaxis 扩展轴位置
	 * @param [in] tool 工具号
	 * @param [in] workPiece 工件号
	 * @param [out] joint_pos 关节位置
	 * @param [in] config 关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @return 错误码
	 */
	errno_t GetInverseKinExaxis(int type, DescPose desc_pos, ExaxisPos exaxis, int tool, int workPiece, JointPos& joint_pos, int config = -1);

	/**
     * @brief 获取机器人8组逆解
     * @param [in] tcfPose 笛卡尔位姿
     * @param [in] tool 工具坐标系
     * @param [in] workpiece 工件坐标系
     * @param [in] exPos 扩展轴位置
     * @param [out] jointPos 输出8组关节角度
     * @return 错误码
     */
	errno_t TCFToAllJoint(DescPose tcfPose, int tool, int workpiece, ExaxisPos exPos, std::vector<JointPos>& jointPos);

	/**
	 * @brief  正运动学求解
	 * @param  [in] joint_pos 关节位置
	 * @param  [out] desc_pos 笛卡尔位姿
	 * @return  错误码
	 */
	errno_t GetForwardKin(JointPos *joint_pos, DescPose *desc_pos);

	/**
	 * @brief 获取当前关节转矩
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] torques 关节转矩
	 * @return  错误码
	 */
	errno_t GetJointTorques(uint8_t flag, float torques[6]);

	/**
	 * @brief  获取当前负载的重量
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] weight 负载重量，单位kg
	 * @return  错误码
	 */
	errno_t GetTargetPayload(uint8_t flag, float *weight);

	/**
	 * @brief  获取当前负载的质心
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] cog 负载质心，单位mm
	 * @return  错误码
	 */
	errno_t GetTargetPayloadCog(uint8_t flag, DescTran *cog);

	/**
	 * @brief  获取当前工具坐标系
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] desc_pos 工具坐标系位姿
	 * @return  错误码
	 */
	errno_t GetTCPOffset(uint8_t flag, DescPose *desc_pos);

	/**
	 * @brief  获取当前工件坐标系
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] desc_pos 工件坐标系位姿
	 * @return  错误码
	 */
	errno_t GetWObjOffset(uint8_t flag, DescPose *desc_pos);

	/**
	 * @brief  获取关节软限位角度
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] negative  负限位角度，单位deg
	 * @param  [out] positive  正限位角度，单位deg
	 * @return  错误码
	 */
	errno_t GetJointSoftLimitDeg(uint8_t flag, float negative[6], float positive[6]);

	/**
	 * @brief  获取系统时间
	 * @param  [out] t_ms 单位ms
	 * @return  错误码
	 */
	errno_t GetSystemClock(float *t_ms);

	/**
	 * @brief  获取机器人当前关节位置
	 * @param  [out]  config  关节空间配置，范围[0~7]
	 * @return  错误码
	 */
	errno_t GetRobotCurJointsConfig(int *config);

	/**
	 * @brief  获取机器人当前速度
	 * @param  [out]  vel  速度，单位mm/s
	 * @return  错误码
	 */
	errno_t GetDefaultTransVel(float *vel);

	/**
	 * @brief  查询机器人运动是否完成
	 * @param  [out]  state  0-未完成，1-完成
	 * @return  错误码
	 */
	errno_t GetRobotMotionDone(uint8_t *state);

	/**
	 * @brief  查询机器人错误码
	 * @param  [out]  maincode  主错误码
	 * @param  [out]  subcode   子错误码
	 * @return  错误码
	 */
	errno_t GetRobotErrorCode(int *maincode, int *subcode);

	/**
	 * @brief  查询机器人示教管理点位数据
	 * @param  [in]  name  点位名
	 * @param  [out]  data   点位数据
	 * @return  错误码
	 */
	errno_t GetRobotTeachingPoint(char name[64], float data[20]);

	/**
	 * @brief  查询机器人运动队列缓存长度
	 * @param  [out]  len  缓存长度
	 * @return  错误码
	 */
	errno_t GetMotionQueueLength(int *len);

	/**
	 * @brief  设置轨迹记录参数
	 * @param  [in] type  记录数据类型，1-关节位置
	 * @param  [in] name  轨迹文件名
	 * @param  [in] period_ms  数据采样周期，固定值2ms或4ms或8ms
	 * @param  [in] di_choose  DI选择,bit0~bit7对应控制箱DI0~DI7，bit8~bit9对应末端DI0~DI1，0-不选择，1-选择
	 * @param  [in] do_choose  DO选择,bit0~bit7对应控制箱DO0~DO7，bit8~bit9对应末端DO0~DO1，0-不选择，1-选择
	 * @return  错误码
	 */
	errno_t SetTPDParam(int type, char name[30], int period_ms, uint16_t di_choose, uint16_t do_choose);

	/**
	 * @brief  开始轨迹记录
	 * @param  [in] type  记录数据类型，1-关节位置
	 * @param  [in] name  轨迹文件名
	 * @param  [in] period_ms  数据采样周期，固定值2ms或4ms或8ms
	 * @param  [in] di_choose  DI选择,bit0~bit7对应控制箱DI0~DI7，bit8~bit9对应末端DI0~DI1，0-不选择，1-选择
	 * @param  [in] do_choose  DO选择,bit0~bit7对应控制箱DO0~DO7，bit8~bit9对应末端DO0~DO1，0-不选择，1-选择
	 * @return  错误码
	 */
	errno_t SetTPDStart(int type, char name[30], int period_ms, uint16_t di_choose, uint16_t do_choose);

	/**
	 * @brief  停止轨迹记录
	 * @return  错误码
	 */
	errno_t SetWebTPDStop();

	/**
	 * @brief  删除轨迹记录
	 * @param  [in] name  轨迹文件名
	 * @return  错误码
	 */
	errno_t SetTPDDelete(char name[30]);

	/**
	 * @brief  轨迹预加载
	 * @param  [in] name  轨迹文件名
	 * @return  错误码
	 */
	errno_t LoadTPD(char name[30]);

	/**
	 * @brief  获取轨迹起始位姿
	 * @param  [in] name 轨迹文件名
	 * @return  错误码
	 */
	errno_t GetTPDStartPose(char name[30], DescPose *desc_pose);

	/**
	 * @brief  轨迹复现
	 * @param  [in] name  轨迹文件名
	 * @param  [in] blend 0-不平滑，1-平滑
	 * @param  [in] ovl  速度缩放百分比，范围[0~100]
	 * @return  错误码
	 */
	errno_t MoveTPD(char name[30], uint8_t blend, float ovl);

	/**
	 * @brief 运动到TPD轨迹记录起点
	 * @param [in] name 轨迹文件名
	 * @param [in] moveType 运动类型；0-PTP; 1-LIN
	 * @param [in] ovl 速度缩放百分比，范围[0~100]
	 * @return 错误码
	 */
	errno_t MoveToTPDStart(char name[30], uint8_t moveType, float ovl);

	/**
	 * @brief  轨迹预处理
	 * @param  [in] name  轨迹文件名
	 * @param  [in] ovl 速度缩放百分比，范围[0~100]
	 * @param  [in] opt 1-控制点，默认为1
	 * @return  错误码
	 */
	errno_t LoadTrajectoryJ(char name[30], float ovl, int opt);

	/**
	 * @brief  轨迹复现
	 * @return  错误码
	 */
	errno_t MoveTrajectoryJ();

	/**
	 * @brief  获取轨迹起始位姿
	 * @param  [in] name 轨迹文件名
	 * @return  错误码
	 */
	errno_t GetTrajectoryStartPose(char name[30], DescPose *desc_pose);

	/**
	 * @brief  获取轨迹点编号
	 * @return  错误码
	 */
	errno_t GetTrajectoryPointNum(int *pnum);

	/**
	 * @brief 设置轨迹运行中的速度
	 * @param [in] ovl 速度百分比[0-100.0]
	 * @param [in] mode 模式；0-降速模式；1-直接切换
	 * @return 错误码
	 */
	errno_t SetTrajectoryJSpeed(float ovl, int mode = 0);

	/**
	 * @brief  设置轨迹运行中的力和扭矩
	 * @param  [in] ft 三个方向的力和扭矩，单位N和Nm
	 * @return  错误码
	 */
	errno_t SetTrajectoryJForceTorque(ForceTorque *ft);

	/**
	 * @brief  设置轨迹运行中的沿x方向的力
	 * @param  [in] fx 沿x方向的力，单位N
	 * @return  错误码
	 */
	errno_t SetTrajectoryJForceFx(double fx);

	/**
	 * @brief  设置轨迹运行中的沿y方向的力
	 * @param  [in] fy 沿y方向的力，单位N
	 * @return  错误码
	 */
	errno_t SetTrajectoryJForceFy(double fy);

	/**
	 * @brief  设置轨迹运行中的沿z方向的力
	 * @param  [in] fz 沿x方向的力，单位N
	 * @return  错误码
	 */
	errno_t SetTrajectoryJForceFz(double fz);

	/**
	 * @brief  设置轨迹运行中的绕x轴的扭矩
	 * @param  [in] tx 绕x轴的扭矩，单位Nm
	 * @return  错误码
	 */
	errno_t SetTrajectoryJTorqueTx(double tx);

	/**
	 * @brief  设置轨迹运行中的绕x轴的扭矩
	 * @param  [in] ty 绕y轴的扭矩，单位Nm
	 * @return  错误码
	 */
	errno_t SetTrajectoryJTorqueTy(double ty);

	/**
	 * @brief  设置轨迹运行中的绕x轴的扭矩
	 * @param  [in] tz 绕z轴的扭矩，单位Nm
	 * @return  错误码
	 */
	errno_t SetTrajectoryJTorqueTz(double tz);

	/**
	 * @brief  设置开机自动加载默认的作业程序
	 * @param  [in] flag  0-开机不自动加载默认程序，1-开机自动加载默认程序
	 * @param  [in] program_name 作业程序名，如"movej.lua"
	 * @return  错误码
	 */
	errno_t LoadDefaultProgConfig(uint8_t flag, char program_name[64]);

	/**
	 * @brief  加载指定的作业程序
	 * @param  [in] program_name 作业程序名，如"movej.lua"
	 * @return  错误码
	 */
	errno_t ProgramLoad(char program_name[64]);

	/**
	 * @brief  获取已加载的作业程序名
	 * @param  [out] program_name 作业程序名，如"movej.lua"
	 * @return  错误码
	 */
	errno_t GetLoadedProgram(char program_name[64]);

	/**
	 * @brief  获取当前机器人作业程序执行的行号
	 * @param  [out] line  行号
	 * @return  错误码
	 */
	errno_t GetCurrentLine(int *line);

	/**
	 * @brief  运行当前加载的作业程序
	 * @return  错误码
	 */
	errno_t ProgramRun();

	/**
	 * @brief  暂停当前运行的作业程序
	 * @return  错误码
	 */
	errno_t ProgramPause();

	/**
	 * @brief  恢复当前暂停的作业程序
	 * @return  错误码
	 */
	errno_t ProgramResume();

	/**
	 * @brief  终止当前运行的作业程序
	 * @return  错误码
	 */
	errno_t ProgramStop();

	/**
	 * @brief  获取机器人作业程序执行状态
	 * @param  [out]  state 1-程序停止或无程序运行，2-程序运行中，3-程序暂停
	 * @return  错误码
	 */
	errno_t GetProgramState(uint8_t *state);

	/**
	 * @brief  配置夹爪
	 * @param  [in] company  夹爪厂商，1-ROBOTIQ，2-慧灵，3-天机，4-大寰，5-知行，6-钧舵，7-美团，8-增广
	 * @param  [in] device  设备号，ROBOTIQ(0-2F-85;1-2F-140;2-真空夹爪;3-三指夹爪;4-Hand-E)，
								   慧灵(0-Z-EFG-RNM;1-Z-EFG-100;2-Z-EFG-20P;3-Z-EFG-50)，天机(0-TEG-110)，大寰(0-PGI-140)，
								   知行(0-CTPM2F20)，钧舵(0-RG,1-REG)，美团(0-MT-ACTUATOR)，增广(0-RM-GB-11-40-2-ITG)
	 * @param  [in] softvesion  软件版本号，暂不使用，默认为0
	 * @param  [in] bus 设备挂在末端总线位置，暂不使用，默认为0
	 * @return  错误码
	 */
	errno_t SetGripperConfig(int company, int device, int softvesion, int bus);

	/**
	 *@brief  获取夹爪配置
	 *@param  [out] company  夹爪厂商，1-Robotiq，2-慧灵，3-天机，4-大寰，5-知行，6-钧舵，7-美团，8-增广
	 *@param  [out] device  设备号，ROBOTIQ(0-2F-85;1-2F-140;2-真空夹爪;3-三指夹爪;4-Hand-E)，
								   慧灵(0-Z-EFG-RNM;1-Z-EFG-100;2-Z-EFG-20P;3-Z-EFG-50)，天机(0-TEG-110)，大寰(0-PGI-140)，
								   知行(0-CTPM2F20)，钧舵(0-RG,1-REG)，美团(0-MT-ACTUATOR)，增广(0-RM-GB-11-40-2-ITG)
	 *@param  [out] softvesion  软件版本号，暂不使用，默认为0
	 *@param  [out] bus 设备挂在末端总线位置，暂不使用，默认为0
	 *@return  错误码
	 */
	errno_t GetGripperConfig(int *company, int *device, int *softvesion, int *bus);

	/**
	 * @brief  激活夹爪
	 * @param  [in] index  夹爪编号
	 * @param  [in] act  0-复位，1-激活
	 * @return  错误码
	 */
	errno_t ActGripper(int index, uint8_t act);

	/**
	 * @brief  控制夹爪
	 * @param  [in] index  夹爪编号
	 * @param  [in] pos  位置百分比，范围[0~100]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] force  力矩百分比，范围[0~100]
	 * @param  [in] max_time  最大等待时间，范围[0~30000]，单位ms
	 * @param  [in] block  0-阻塞，1-非阻塞
	 * @param  [in] type 夹爪类型，0-平行夹爪；1-旋转夹爪
	 * @param  [in] rotNum 旋转圈数
	 * @param  [in] rotVel 旋转速度百分比[0-100]
	 * @param  [in] rotTorque 旋转力矩百分比[0-100]
	 * @return  错误码
	 */
	errno_t MoveGripper(int index, int pos, int vel, int force, int max_time, uint8_t block, int type, double rotNum, int rotVel, int rotTorque);

	/**
	 * @brief 获取夹爪运动状态
	 * @param [out] fault 0-无错误，其他-有错误
	 * @param [out] status 0-运动未完成，1-运动完成未检测到物体，2-运动完成检测到物体，3-运动完成检测到物体掉落
	 * @return 错误码
	 */
	errno_t GetGripperMotionDone(uint16_t *fault, uint8_t *status);

	/**
	 * @brief  获取夹爪激活状态
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] status  bit0~bit15对应夹爪编号0~15，bit=0为未激活，bit=1为激活
	 * @return  错误码
	 */
	errno_t GetGripperActivateStatus(uint16_t *fault, uint16_t *status);

	/**
	 * @brief  获取夹爪位置
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] position  位置百分比，范围0~100%
	 * @return  错误码
	 */
	errno_t GetGripperCurPosition(uint16_t *fault, uint8_t *position);

	/**
	 * @brief  获取夹爪速度
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] speed  速度百分比，范围0~100%
	 * @return  错误码
	 */
	errno_t GetGripperCurSpeed(uint16_t *fault, int8_t *speed);

	/**
	 * @brief  获取夹爪电流
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] current  电流百分比，范围0~100%
	 * @return  错误码
	 */
	errno_t GetGripperCurCurrent(uint16_t *fault, int8_t *current);

	/**
	 * @brief  获取夹爪电压
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] voltage  电压,单位0.1V
	 * @return  错误码
	 */
	errno_t GetGripperVoltage(uint16_t *fault, int *voltage);

	/**
	 * @brief  获取夹爪温度
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] temp  温度，单位℃
	 * @return  错误码
	 */
	errno_t GetGripperTemp(uint16_t *fault, int *temp);

	/**
	 * @brief  获取旋转夹爪的旋转圈数
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] num  旋转圈数
	 * @return  错误码
	 */
	errno_t GetGripperRotNum(uint16_t* fault, double* num);

	/**
	 * @brief  获取旋转夹爪的旋转速度
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] speed  旋转速度百分比
	 * @return  错误码
	 */
	errno_t GetGripperRotSpeed(uint16_t* fault, int* speed);

	/**
	 * @brief  获取旋转夹爪的旋转力矩
	 * @param  [out] fault  0-无错误，1-有错误
	 * @param  [out] torque  旋转力矩百分比
	 * @return  错误码
	 */
	errno_t GetGripperRotTorque(uint16_t* fault, int* torque);

	/**
	 * @brief  计算预抓取点-视觉
	 * @param  [in] desc_pos  抓取点笛卡尔位姿
	 * @param  [in] zlength   z轴偏移量
	 * @param  [in] zangle    绕z轴旋转偏移量
	 * @param  [out] pre_pos  预抓取点
	 * @return  错误码
	 */
	errno_t ComputePrePick(DescPose *desc_pos, double zlength, double zangle, DescPose *pre_pos);

	/**
	 * @brief  计算撤退点-视觉
	 * @param  [in] desc_pos  抓取点笛卡尔位姿
	 * @param  [in] zlength   z轴偏移量
	 * @param  [in] zangle    绕z轴旋转偏移量
	 * @param  [out] post_pos 撤退点
	 * @return  错误码
	 */
	errno_t ComputePostPick(DescPose *desc_pos, double zlength, double zangle, DescPose *post_pos);

	/**
	 * @brief  配置力传感器
	 * @param  [in] company  力传感器厂商，17-坤维科技，19-航天十一院，20-ATI传感器，21-中科米点，22-伟航敏芯，23-NBIT，24-鑫精诚(XJC)，26-NSR
	 * @param  [in] device  设备号，坤维(0-KWR75B)，航天十一院(0-MCS6A-200-4)，ATI(0-AXIA80-M8)，中科米点(0-MST2010)，伟航敏芯(0-WHC6L-YB-10A)，NBIT(0-XLH93003ACS)，鑫精诚XJC(0-XJC-6F-D82)，NSR(0-NSR-FTSensorA)
	 * @param  [in] softvesion  软件版本号，暂不使用，默认为0
	 * @param  [in] bus 设备挂在末端总线位置，暂不使用，默认为0
	 * @return  错误码
	 */
	errno_t FT_SetConfig(int company, int device, int softvesion, int bus);

	/**
	 * @brief  获取力传感器配置
	 * @param  [out] company  力传感器厂商，待定
	 * @param  [out] device  设备号，暂不使用，默认为0
	 * @param  [out] softvesion  软件版本号，暂不使用，默认为0
	 * @param  [out] bus 设备挂在末端总线位置，暂不使用，默认为0
	 * @return  错误码
	 */
	errno_t FT_GetConfig(int *company, int *device, int *softvesion, int *bus);

	/**
	 * @brief  力传感器激活
	 * @param  [in] act  0-复位，1-激活
	 * @return  错误码
	 */
	errno_t FT_Activate(uint8_t act);

	/**
	 * @brief  力传感器校零
	 * @param  [in] act  0-去除零点，1-零点矫正
	 * @return  错误码
	 */
	errno_t FT_SetZero(uint8_t act);

	/**
	 * @brief  设置力传感器参考坐标系
	 * @param  [in] ref  0-工具坐标系，1-基坐标系,2-自定义坐标系
	 * @param  [in] coord  自定义坐标系值
	 * @return  错误码
	 */
	errno_t FT_SetRCS(uint8_t ref, DescPose coord);

	/**
	 * @brief  负载重量辨识记录
	 * @param  [in] id  传感器坐标系编号，范围[1~14]
	 * @return  错误码
	 */
	errno_t FT_PdIdenRecord(int id);

	/**
	 * @brief  负载重量辨识计算
	 * @param  [out] weight  负载重量，单位kg
	 * @return  错误码
	 */
	errno_t FT_PdIdenCompute(float *weight);

	/**
	 * @brief  负载质心辨识记录
	 * @param  [in] id  传感器坐标系编号，范围[1~14]
	 * @param  [in] index 点编号，范围[1~3]
	 * @return  错误码
	 */
	errno_t FT_PdCogIdenRecord(int id, int index);

	/**
	 * @brief  负载质心辨识计算
	 * @param  [out] cog  负载质心，单位mm
	 * @return  错误码
	 */
	errno_t FT_PdCogIdenCompute(DescTran *cog);

	/**
	 * @brief  获取参考坐标系下力/扭矩数据
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] ft  力/扭矩，fx,fy,fz,tx,ty,tz
	 * @return  错误码
	 */
	errno_t FT_GetForceTorqueRCS(uint8_t flag, ForceTorque *ft);

	/**
	 * @brief  获取力传感器原始力/扭矩数据
	 * @param  [in] flag 0-阻塞，1-非阻塞
	 * @param  [out] ft  力/扭矩，fx,fy,fz,tx,ty,tz
	 * @return  错误码
	 */
	errno_t FT_GetForceTorqueOrigin(uint8_t flag, ForceTorque *ft);

	/**
	 * @brief  碰撞守护
	 * @param  [in] flag 0-关闭碰撞守护，1-开启碰撞守护
	 * @param  [in] sensor_id 力传感器编号
	 * @param  [in] select  选择六个自由度是否检测碰撞，0-不检测，1-检测
	 * @param  [in] ft  碰撞力/扭矩，fx,fy,fz,tx,ty,tz
	 * @param  [in] max_threshold 最大阈值
	 * @param  [in] min_threshold 最小阈值
	 * @note   力/扭矩检测范围：(ft-min_threshold, ft+max_threshold)
	 * @return  错误码
	 */
	errno_t FT_Guard(uint8_t flag, int sensor_id, uint8_t select[6], ForceTorque *ft, float max_threshold[6], float min_threshold[6]);

	/**
	 * @brief  恒力控制
	 * @param  [in] flag 0-关闭恒力控制，1-开启恒力控制
	 * @param  [in] sensor_id 力传感器编号
	 * @param  [in] select  选择六个自由度是否检测碰撞，0-不检测，1-检测
	 * @param  [in] ft  碰撞力/扭矩，fx,fy,fz,tx,ty,tz
	 * @param  [in] ft_pid 力pid参数，力矩pid参数
	 * @param  [in] adj_sign 自适应启停控制，0-关闭，1-开启
	 * @param  [in] ILC_sign ILC启停控制， 0-停止，1-训练，2-实操
	 * @param  [in] max_dis 最大调整距离，单位mm
	 * @param  [in] max_ang 最大调整角度，单位deg
	 * @param  [in] filter_Sign 滤波开启标志 0-关；1-开，默认关闭
     * @param  [in] posAdapt_sign 姿态顺应开启标志 0-关；1-开，默认关闭
     * @param  [in] isNoBlock 阻塞标志，0-阻塞；1-非阻塞
	 * @return  错误码
	 */
	errno_t FT_Control(uint8_t flag, int sensor_id, uint8_t select[6], ForceTorque *ft, float ft_pid[6], uint8_t adj_sign, 
	uint8_t ILC_sign, float max_dis, float max_ang, int filter_Sign = 0, int posAdapt_sign = 0, int isNoBlock = 0);

	/**
	 * @brief  恒力控制
	 * @param  [in] flag 0-关闭恒力控制，1-开启恒力控制
	 * @param  [in] sensor_id 力传感器编号
	 * @param  [in] select  选择六个自由度是否检测碰撞，0-不检测，1-检测
	 * @param  [in] ft  碰撞力/扭矩，fx,fy,fz,tx,ty,tz
	 * @param  [in] ft_pid 力pid参数，力矩pid参数
	 * @param  [in] adj_sign 自适应启停控制，0-关闭，1-开启
	 * @param  [in] ILC_sign ILC启停控制， 0-停止，1-训练，2-实操
	 * @param  [in] max_dis 最大调整距离，单位mm
	 * @param  [in] max_ang 最大调整角度，单位deg
	 * @param  [in] M rx、ry质量参数[0.1-10],默认2
	 * @param  [in] B rx、ry阻尼参数[0.1-50],默认8
	 * @param  [in] polishRadio 打磨半径，单位mm
	 * @param  [in] filter_Sign 滤波开启标志 0-关；1-开，默认关闭
	 * @param  [in] posAdapt_sign 姿态顺应开启标志 0-关；1-开，默认关闭
	 * @param  [in] isNoBlock 阻塞标志，0-阻塞；1-非阻塞
	 * @return  错误码
	 */
	errno_t FT_Control(uint8_t flag, int sensor_id, uint8_t select[6], ForceTorque* ft, float ft_pid[6], uint8_t adj_sign, 
	uint8_t ILC_sign, float max_dis, float max_ang, double M[2], double B[2], double polishRadio = 0.0, int filter_Sign = 0, int posAdapt_sign = 0,  int isNoBlock = 0);

	/**
	 * @brief  恒力控制
	 * @param  [in] flag 0-关闭恒力控制，1-开启恒力控制
	 * @param  [in] sensor_id 力传感器编号
	 * @param  [in] select  选择六个自由度是否检测碰撞，0-不检测，1-检测
	 * @param  [in] ft  碰撞力/扭矩，fx,fy,fz,tx,ty,tz
	 * @param  [in] ft_pid 力pid参数，力矩pid参数
	 * @param  [in] adj_sign 自适应启停控制，0-关闭，1-开启
	 * @param  [in] ILC_sign ILC启停控制， 0-停止，1-训练，2-实操
	 * @param  [in] max_dis 最大调整距离，单位mm
	 * @param  [in] max_ang 最大调整角度，单位deg
	 * @param  [in] M rx、ry质量参数[0.1-10],默认2
	 * @param  [in] B rx、ry阻尼参数[0.1-50],默认8
	 * @param  [in] threshold rx、ry启动阈值[0-10],默认0.2
	 * @param  [in] adjustCoeff rx、ry力矩调节系数[0-1],默认1
	 * @param  [in] polishRadio 打磨半径，单位mm
	 * @param  [in] filter_Sign 滤波开启标志 0-关；1-开，默认关闭
	 * @param  [in] posAdapt_sign 姿态顺应开启标志 0-关；1-开，默认关闭
	 * @param  [in] isNoBlock 阻塞标志，0-阻塞；1-非阻塞
	 * @return  错误码
	 */
	errno_t FT_Control(uint8_t flag, int sensor_id, uint8_t select[6], ForceTorque* ft, float ft_pid[6], uint8_t adj_sign, 
		uint8_t ILC_sign, float max_dis, float max_ang, double M[2], double B[2], double threshold[2], double adjustCoeff[2], double polishRadio = 0.0, int filter_Sign = 0, int posAdapt_sign = 0, int isNoBlock = 0);


	/**
	 * @brief 螺旋线探索
	 * @param [in] rcs 参考坐标系，0-工具坐标系，1-基坐标系
	 * @param [in] dr 每圈半径进给量
	 * @param [in] ft 插入动作触发力，单位N
	 * @param [in] max_t_ms 最大探索时间，单位ms
	 * @param [in] max_vel 最大线速度，单位mm/s
	 * @param [in] strategy 未检测到力/力矩的处理策略，0-报错；1-警告，继续运动
	 * @return 错误码
	 */
	errno_t FT_SpiralSearch(int rcs, float dr, float ft, float max_t_ms, float max_vel, int strategy = 0);

	/**
	 * @brief 旋转插入
	 * @param [in] rcs 参考坐标系，0-工具坐标系，1-基坐标系
	 * @param [in] angVelRot 旋转角速度，单位deg/s
	 * @param [in] ft  力/扭矩阈值，fx,fy,fz,tx,ty,tz，范围[0~100]
	 * @param [in] max_angle 最大旋转角度，单位deg
	 * @param [in] orn 力/扭矩方向，1-沿z轴方向，2-绕z轴方向
	 * @param [in] max_angAcc 最大旋转加速度，单位deg/s^2，暂不使用，默认为0
	 * @param [in] rotorn  旋转方向，1-顺时针，2-逆时针
	 * @param [in] strategy 未检测到力/力矩的处理策略，0-报错；1-警告，继续运动
	 * @return  错误码
	 */
	errno_t FT_RotInsertion(int rcs, float angVelRot, float ft, float max_angle, uint8_t orn, float max_angAcc, uint8_t rotorn, int strategy = 0);

	/**
	 * @brief 直线插入
	 * @param [in] rcs 参考坐标系，0-工具坐标系，1-基坐标系
	 * @param [in] ft  动作终止力阈值，单位N，范围[0~100]
	 * @param [in] lin_v 直线速度，单位mm/s
	 * @param [in] lin_a 直线加速度，单位mm/s^2，暂不使用
	 * @param [in] max_dis 最大插入距离，单位mm
	 * @param [in] linorn  插入方向，0-负方向，1-正方向
	 * @param [in] strategy 未检测到力/力矩的处理策略，0-报错；1-警告，继续运动
	 * @return 错误码
	 */
	errno_t FT_LinInsertion(int rcs, float ft, float lin_v, float lin_a, float max_dis, uint8_t linorn, int strategy = 0);

	/**
	 * @brief 表面定位
	 * @param [in] rcs 参考坐标系，0-工具坐标系，1-基坐标系
	 * @param [in] dir  移动方向，1-正方向，2-负方向
	 * @param [in] axis 移动轴，1-x轴，2-y轴，3-z轴
	 * @param [in] lin_v 探索直线速度，单位mm/s
	 * @param [in] lin_a 探索直线加速度，单位mm/s^2，暂不使用，默认为0
	 * @param [in] max_dis 最大探索距离，单位mm
	 * @param [in] ft  动作终止力阈值，单位N
	 * @param [in] strategy 未检测到力/力矩的处理策略，0-报错；1-警告，继续运动
	 * @return 错误码
	 */
	errno_t FT_FindSurface(int rcs, uint8_t dir, uint8_t axis, float lin_v, float lin_a, float max_dis, float ft, int strategy = 0);

	/**
	 * @brief  计算中间平面位置开始
	 * @return  错误码
	 */
	errno_t FT_CalCenterStart();

	/**
	 * @brief  计算中间平面位置结束
	 * @param  [out] pos 中间平面位姿
	 * @return  错误码
	 */
	errno_t FT_CalCenterEnd(DescPose *pos);

	/**
	 * @brief  柔顺控制开启
	 * @param  [in] p 位置调节系数或柔顺系数
	 * @param  [in] force 柔顺开启力阈值，单位N
	 * @return  错误码
	 */
	errno_t FT_ComplianceStart(float p, float force);

	/**
	 * @brief  柔顺控制关闭
	 * @return  错误码
	 */
	errno_t FT_ComplianceStop();

	/**
	 * @brief 负载辨识初始化
	 * @return 错误码
	 */
	errno_t LoadIdentifyDynFilterInit();

	/**
	 * @brief 负载辨识初始化
	 * @return 错误码
	 */
	errno_t LoadIdentifyDynVarInit();

	/**
	 * @brief 负载辨识主程序
	 * @param [in] joint_torque 关节扭矩
	 * @param [in] joint_pos 关节位置
	 * @param [in] t 采样周期
	 * @return 错误码
	 */
	errno_t LoadIdentifyMain(double joint_torque[6], double joint_pos[6], double t);

	/**
	 * @brief 获取负载辨识结果
	 * @param [in] gain
	 * @param [out] weight 负载重量
	 * @param [out] cog 负载质心
	 * @return 错误码
	 */
	errno_t LoadIdentifyGetResult(double gain[12], double *weight, DescTran *cog);

	/**
	 * @brief 传动带启动、停止
	 * @param [in] status 状态，1-启动，0-停止
	 * @return 错误码
	 */
	errno_t ConveyorStartEnd(uint8_t status);

	/**
	 * @brief 记录IO检测点
	 * @return 错误码
	 */
	errno_t ConveyorPointIORecord();

	/**
	 * @brief 记录A点
	 * @return 错误码
	 */
	errno_t ConveyorPointARecord();

	/**
	 * @brief 记录参考点
	 * @return 错误码
	 */
	errno_t ConveyorRefPointRecord();

	/**
	 * @brief 记录B点
	 * @return 错误码
	 */
	errno_t ConveyorPointBRecord();

	/**
	 * @brief 传送带工件IO检测
	 * @param [in] max_t 最大检测时间，单位ms
	 * @return 错误码
	 */
	errno_t ConveyorIODetect(int max_t);

	/**
	 * @brief 获取物体当前位置
	 * @param [in] mode
	 * @return 错误码
	 */
	errno_t ConveyorGetTrackData(int mode);

	/**
	 * @brief 传动带跟踪开始
	 * @param [in] status 状态，1-启动，0-停止
	 * @return 错误码
	 */
	errno_t ConveyorTrackStart(uint8_t status);

	/**
	 * @brief 传动带跟踪停止
	 * @return 错误码
	 */
	errno_t ConveyorTrackEnd();

	/**
	 * @brief 传动带参数配置
	 * @param [in] para[0] 编码器通道 1~2
	 * @param [in] para[1] 编码器转一圈的脉冲数
	 * @param [in] para[2] 编码器转一圈传送带行走距离
	 * @param [in] para[3] 工件坐标系编号 针对跟踪运动功能选择工件坐标系编号，跟踪抓取、TPD跟踪设为0
	 * @param [in] para[4] 是否配视觉  0 不配  1 配
	 * @param [in] para[5] 速度比  针对传送带跟踪抓取选项（1-100）  其他选项默认为1 
	 * @param [in] followType 跟踪运动类型，0-跟踪运动；1-追检运动
	 * @param [in] startDis 追检抓取需要设置， 跟踪起始距离， -1：自动计算(工件到达机器人下方后自动追检)，单位mm， 默认值0
	 * @param [in] endDis 追检抓取需要设置，跟踪终止距离， 单位mm， 默认值100
	 * @return 错误码
	 */
	errno_t ConveyorSetParam(float para[6], int followType = 0, int startDis = 0, int endDis = 100);

	/**
	* @brief 传送带原地跟踪参数配置
	* @param [in] trackMode 0-时间；1-距离；2-时间和距离任意满足一个
	* @param [in] trackTime 跟踪时间，单位s
	* @param [in] trackDis 跟踪距离，单位mm
	* @return 错误码
	*/
	int SetStationaryTrackPara(int trackMode, double trackTime, int trackDis);

	/**
	 * @brief 传动带抓取点补偿
	 * @param [in] cmp 补偿位置 double[3]{x, y, z}
	 * @return 错误码
	 */
	errno_t ConveyorCatchPointComp(double cmp[3]);

	/**
	 * @brief 直线运动
	 * @param [in] status 状态，1-启动，0-停止
	 * @return 错误码
	 */
	errno_t TrackMoveL(char name[32], int tool, int wobj, float vel, float acc, float ovl, float blendR, uint8_t flag, uint8_t type);

	/**
	 * @brief 获取SSH公钥
	 * @param [out] keygen 公钥
	 * @return 错误码
	 */
	errno_t GetSSHKeygen(char keygen[1024]);

	/**
	 * @brief 下发SCP指令
	 * @param [in] mode 0-上传（上位机->控制器），1-下载（控制器->上位机）
	 * @param [in] sshname 上位机用户名
	 * @param [in] sship 上位机ip地址
	 * @param [in] usr_file_url 上位机文件路径
	 * @param [in] robot_file_url 机器人控制器文件路径
	 * @return 错误码
	 */
	errno_t SetSSHScpCmd(int mode, char sshname[32], char sship[32], char usr_file_url[128], char robot_file_url[128]);

	/**
	 * @brief 计算指定路径下文件的MD5值
	 * @param [in] file_path 文件路径包含文件名，默认Traj文件夹路径为:"/fruser/traj/",如"/fruser/traj/trajHelix_aima_1.txt"
	 * @param [out] md5 文件MD5值
	 * @return 错误码
	 */
	errno_t ComputeFileMD5(char file_path[256], char md5[256]);

	/**
	 * @brief 获取机器人急停状态
	 * @param [out] state 急停状态，0-非急停，1-急停
	 * @return 错误码
	 */
	errno_t GetRobotEmergencyStopState(uint8_t *state);

	/**
	 * @brief 获取SDK与机器人的通讯状态
	 * @param [out] state 通讯状态，0-通讯正常;1-通讯断开;2-正在重连
	 * @return 错误码
	 */
	errno_t GetSDKComState(int *state);

	/**
	 * @brief 获取安全停止信号
	 * @param [out]  si0_state 安全停止信号SI0
	 * @param [out]  si1_state 安全停止信号SI1
	 */
	errno_t GetSafetyStopState(uint8_t *si0_state, uint8_t *si1_state);

	/**
	 * @brief 获取机器人软件版本
	 * @param[out]	robotModel 机器人型号
	 * @param[out]	webversion web版本
	 * @param[out]	controllerVersion 控制器版本
	 * @return 错误码
	 */
	errno_t GetSoftwareVersion(char robotModel[64], char webVersion[64], char controllerVersion[64]);

	/**
	 * @brief 获取机器人硬件版本
	 * @param[out] ctrlBoxBoardversion 控制箱载板硬件版本
	 * @param[out] driver1version 驱动器1硬件版本
	 * @param[out] driver2version 驱动器2硬件版本
	 * @param[out] driver3version 驱动器3硬件版本
	 * @param[out] driver4version 驱动器4硬件版本
	 * @param[out] driver5version 驱动器5硬件版本
	 * @param[out] driver6version 驱动器6硬件版本
	 * @param[out] endBoardversion 未端版硬件版本
	 */
	errno_t GetHardwareVersion(char ctrlBoxBoardversion[128], char driver1version[128], char driver2version[128],
							   char driver3version[128], char driver4version[128], char driver5version[128],
							   char driver6version[128], char endBoardversion[128]);

	/**
	 * @brief 获取机器人固件版本
	 * @param[out] ctrlBoxBoardversion 控制箱载板固件版本
	 * @param[out] driver1version 驱动器1固件版本
	 * @param[out] driver2version 驱动器2固件版本
	 * @param[out] driver3version 驱动器3固件版本
	 * @param[out] driver4version 驱动器4固件版本
	 * @param[out] driver5version 驱动器5固件版本
	 * @param[out] driver6version 驱动器6固件版本
	 * @param[out] endBoardversion 未端版固件版本
	 */
	errno_t GetFirmwareVersion(char ctrlBoxBoardversion[128], char driver1version[128], char driver2version[128],
							   char driver3version[128], char driver4version[128], char driver5version[128],
							   char driver6version[128], char endBoardversion[128]);

	/**
	 * @brief 获取机器人DH参数补偿值
	 * @param [out] dhCompensation 机器人DH参数补偿值(mm) [cmpstD1,cmpstA2,cmpstA3,cmpstD4,cmpstD5,cmpstD6]
	 * @return 错误码
	 */
	errno_t GetDHCompensation(double dhCompensation[6]);

	/**
	 * @brief 点位表切换并应用
	 * @param [in] pointTableName 要切换的点位表名称    pointTable1.db
	 * @return 错误码
	 */
	errno_t PointTableSwitch(const std::string pointTableName);

	/**
	 * @brief 下载点位表数据库
	 * @param [in] pointTableName 要下载的点位表名称    pointTable1.db
	 * @param [in] saveFilePath 下载点位表的存储路径   C://test/
	 * @return 错误码
	 */
	errno_t PointTableDownLoad(const std::string &pointTableName, const std::string &saveFilePath);

	/**
	 * @brief 上传点位表数据库
	 * @param [in] pointTableFilePath 上传点位表的全路径名   C://test/pointTable1.db
	 * @return 错误码
	 */
	errno_t PointTableUpLoad(const std::string &pointTableFilePath);

	/**
	 * @brief 点位表更新lua文件
	 * @param [in] pointTableName 要切换的点位表名称   "pointTable1.db",当点位表为空，即""时，表示将lua程序更新为未应用点位表的初始程序
	 * @param [in] luaFileName 要更新的lua文件名称   "testPointTable.lua"
	 * @param [out] errorStr 切换点位表错误信息
	 * @return 错误码
	 */
	errno_t PointTableUpdateLua(const std::string &pointTableName, const std::string &luaFileName);

	/**
	 * @brief 焊接开始
	 * @param [in] ioType io类型 0-控制器IO； 1-数字通信协议UDP；2-数字通信协议ModbusTCP
	 * @param [in] arcNum 焊机配置文件编号
	 * @param [in] timeout 起弧超时时间
	 * @return 错误码
	 */
	errno_t ARCStart(int ioType, int arcNum, int timeout);

	/**
	 * @brief 焊接结束
	 * @param [in] ioType io类型 0-控制器IO； 1-扩展IO
	 * @param [in] arcNum 焊机配置文件编号
	 * @param [in] timeout 熄弧超时时间
	 * @return 错误码
	 */
	errno_t ARCEnd(int ioType, int arcNum, int timeout);

	/**
	 * @brief 设置焊接电流与输出模拟量对应关系
	 * @param [in] currentMin 焊接电流-模拟量输出线性关系左侧点电流值(A)
	 * @param [in] currentMax 焊接电流-模拟量输出线性关系右侧点电流值(A)
	 * @param [in] outputVoltageMin 焊接电流-模拟量输出线性关系左侧点模拟量输出电压值(V)
	 * @param [in] outputVoltageMax 焊接电流-模拟量输出线性关系右侧点模拟量输出电压值(V)
	 * @param [in] AOIndex 焊接电流模拟量输出端口
	 * @return 错误码
	 */
	errno_t WeldingSetCurrentRelation(double currentMin, double currentMax, double outputVoltageMin, double outputVoltageMax, int AOIndex = 0);

	/**
	 * @brief 设置焊接电压与输出模拟量对应关系
	 * @param [in] weldVoltageMin 焊接电压-模拟量输出线性关系左侧点焊接电压值(A)
	 * @param [in] weldVoltageMax 焊接电压-模拟量输出线性关系右侧点焊接电压值(A)
	 * @param [in] outputVoltageMin 焊接电压-模拟量输出线性关系左侧点模拟量输出电压值(V)
	 * @param [in] outputVoltageMax 焊接电压-模拟量输出线性关系右侧点模拟量输出电压值(V)
	 * @param [in] AOIndex 焊接电压模拟量输出端口
	 * @return 错误码
	 */
	errno_t WeldingSetVoltageRelation(double weldVoltageMin, double weldVoltageMax, double outputVoltageMin, double outputVoltageMax, int AOIndex = 1);

	/**
	 * @brief 获取焊接电流与输出模拟量对应关系
	 * @param [out] currentMin 焊接电流-模拟量输出线性关系左侧点电流值(A)
	 * @param [out] currentMax 焊接电流-模拟量输出线性关系右侧点电流值(A)
	 * @param [out] outputVoltageMin 焊接电流-模拟量输出线性关系左侧点模拟量输出电压值(V)
	 * @param [out] outputVoltageMax 焊接电流-模拟量输出线性关系右侧点模拟量输出电压值(V)
	 * @param [out] AOIndex 焊接电流模拟量输出端口
	 * @return 错误码
	 */
	errno_t WeldingGetCurrentRelation(double *currentMin, double *currentMax, double *outputVoltageMin, double *outputVoltageMax, int* AOIndex);

	/**
	 * @brief 获取焊接电压与输出模拟量对应关系
	 * @param [out] weldVoltageMin 焊接电压-模拟量输出线性关系左侧点焊接电压值(A)
	 * @param [out] weldVoltageMax 焊接电压-模拟量输出线性关系右侧点焊接电压值(A)
	 * @param [out] outputVoltageMin 焊接电压-模拟量输出线性关系左侧点模拟量输出电压值(V)
	 * @param [out] outputVoltageMax 焊接电压-模拟量输出线性关系右侧点模拟量输出电压值(V)
	 * @param [out] AOIndex 焊接电压模拟量输出端口
	 * @return 错误码
	 */
	errno_t WeldingGetVoltageRelation(double *weldVoltageMin, double *weldVoltageMax, double *outputVoltageMin, double *outputVoltageMax, int* AOIndex);

	/**
	 * @brief 设置焊接电流
	 * @param [in] ioType 控制IO类型 0-控制箱IO；1-扩展IO
	 * @param [in] current 焊接电流值(A)
	 * @param [in] AOIndex 焊接电流控制箱模拟量输出端口(0-1)
	 * @param [in] blend 是否平滑 0-不平滑；1-平滑
	 * @return 错误码
	 */
	errno_t WeldingSetCurrent(int ioType, double current, int AOIndex, int blend);

	/**
	 * @brief 设置焊接电压
	 * @param [in] ioType 控制IO类型 0-控制箱IO；1-扩展IO
	 * @param [in] voltage 焊接电压值(A)
	 * @param [in] AOIndex 焊接电压控制箱模拟量输出端口(0-1)
	 * @param [in] blend 是否平滑 0-不平滑；1-平滑
	 * @return 错误码
	 */
	errno_t WeldingSetVoltage(int ioType, double voltage, int AOIndex, int blend);

	/**
	 * @brief 设置摆动参数
	 * @param [in] weaveNum 摆焊参数配置编号[0-7]
	 * @param [in] weaveType 摆动类型 0-三角波摆动(LIN/ARC/Circle)；1-垂直L型三角波摆动(LIN/ARC/Circle)；2-圆形摆动-顺时针(LIN)；3-圆形摆动-逆时针(LIN)；4-正弦波摆动(LIN/ARC/Circle)；5-垂直L型正弦波摆动(LIN/ARC/Circle)；6-立焊三角摆动[0-9]
	 * @param [in] weaveFrequency 摆动频率(Hz)[>0]
	 * @param [in] weaveIncStayTime 摆动等待时间 0-周期不包含等待时间；1-周期包含等待时间[0-1]
	 * @param [in] weaveRange 摆动幅度(mm)[>0]
	 * @param [in] weaveLeftRange 垂直三角摆动左侧边长度(mm)[>=0]
	 * @param [in] weaveRightRange 垂直三角摆动右侧边长度(mm)[>=]
	 * @param [in] additionalStayTime 垂直三角摆动零点停留时间(mm)[>=0]
	 * @param [in] weaveLeftStayTime 摆动左停留时间(ms)[>=0]
	 * @param [in] weaveRightStayTime 摆动右停留时间(ms)[>=0]
	 * @param [in] weaveCircleRadio 圆形摆动-回调比例(0-100%)
	 * @param [in] weaveStationary 摆动位置等待，0-等待时间内位置继续移动；1-等待时间内位置静止[0-1]
	 * @param [in] weaveYawAngle 摆动方向方位角(绕摆动Z轴旋转)，单位°[-180-180]
	 * @param [in] weaveRotAngle 摆动方向侧倾角(绕摆动X轴偏转)，单位°[-180-180]
	 * @param [in] weavePendulumLength 摇枪摆动的摆长，单位mm 
	 * @param [in] weavePendulumAngle 摇枪摆动的摆角，单位°
	 * @return 错误码
	 */
	errno_t WeaveSetPara(int weaveNum, int weaveType, double weaveFrequency, 
                            int weaveIncStayTime, double weaveRange, double weaveLeftRange, 
                            double weaveRightRange, int additionalStayTime, int weaveLeftStayTime, 
                            int weaveRightStayTime, int weaveCircleRadio, int weaveStationary, double weaveYawAngle, 
							double weaveRotAngle = 0, double weavePendulumLength = 0, double weavePendulumAngle = 0);

	/**
	 * @brief 即时设置摆动参数
	 * @param [in] weaveNum 摆焊参数配置编号
	 * @param [in] weaveType 摆动类型 0-平面三角波摆动；1-垂直L型三角波摆动；2-顺时针圆形摆动；3-逆时针圆形摆动；4-平面正弦波摆动；5-垂直L型正弦波摆动；6-垂直三角波摆动；7-垂直正弦波摆动
	 * @param [in] weaveFrequency 摆动频率(Hz)
	 * @param [in] weaveIncStayTime 等待模式 0-周期不包含等待时间；1-周期包含等待时间
	 * @param [in] weaveRange 摆动幅度(mm)
	 * @param [in] weaveLeftStayTime 摆动左停留时间(ms)
	 * @param [in] weaveRightStayTime 摆动右停留时间(ms)
	 * @param [in] weaveCircleRadio 圆形摆动-回调比率(0-100%)
	 * @param [in] weaveStationary 摆动位置等待，0-等待时间内位置继续移动；1-等待时间内位置静止
	 * @return 错误码
	 */
	errno_t WeaveOnlineSetPara(int weaveNum, int weaveType, double weaveFrequency, int weaveIncStayTime, double weaveRange, int weaveLeftStayTime, int weaveRightStayTime, int weaveCircleRadio, int weaveStationary);

	/**
	 * @brief 摆动开始
	 * @param [in] weaveNum 摆焊参数配置编号
	 * @return 错误码
	 */
	errno_t WeaveStart(int weaveNum);

	/**
	 * @brief 摆动结束
	 * @param [in] weaveNum 摆焊参数配置编号
	 * @return 错误码
	 */
	errno_t WeaveEnd(int weaveNum);

	/**
	 * @brief 设置摆动结束回周期零点
	 * @param [in] flag 摆动结束是否回周期零点；0-不回周期零点；1-回周期零点
	 * @return 错误码
	 */
	errno_t SetWeaveBackCenterConfig(int flag);

	/**
	 * @brief 获取摆动结束回周期零点参数
	 * @param [out] flag 摆动结束是否回周期零点；0-不回周期零点；1-回周期零点
	 * @return 错误码
	 */
	errno_t GetWeaveBackCenterConfig(int& flag);

	/**
	 * @brief 设置摆动实时偏移
	 * @param [in] offset 实时偏移量[mm，°]
	 * @return 错误码
	 */
	errno_t SetWeaveOffsetRT(DescPose offset);

	/**
	 * @brief 设置运动实时偏移
	 * @param [in] mode 摆动坐标系；0-工件坐标系；1-基坐标系；2-工具坐标系；3-摆动坐标系
	 * @param [in] offset 实时偏移量[mm，°]
	 * @return 错误码
	 */
	errno_t SetCartOffsetRT(int mode, DescPose offset);

	/**
	 * @brief 正向送丝
	 * @param [in] ioType io类型  0-控制器IO；1-扩展IO
	 * @param [in] wireFeed 送丝控制  0-停止送丝；1-送丝
	 * @return 错误码
	 */
	errno_t SetForwardWireFeed(int ioType, int wireFeed);

	/**
	 * @brief 反向送丝
	 * @param [in] ioType io类型  0-控制器IO；1-扩展IO
	 * @param [in] wireFeed 送丝控制  0-停止送丝；1-送丝
	 * @return 错误码
	 */
	errno_t SetReverseWireFeed(int ioType, int wireFeed);

	/**
	 * @brief 送气
	 * @param [in] ioType io类型  0-控制器IO；1-扩展IO
	 * @param [in] airControl 送气控制  0-停止送气；1-送气
	 * @return 错误码
	 */
	errno_t SetAspirated(int ioType, int airControl);

	/**
	 *@brief段焊开始
	 *@param[in]startDesePos 起始点笛卡尔位置
	 *@param[in]endDesePos 结束点笛卡尔位姿
	 *@param[in]startJPos 起始点关节位姿
	 *@param[in]endJPos 结束点关节位姿
	 *@param[in]weldLength 焊接段长度(mm)
	 *@param[in]noWeldLength 非焊接段长度(mm)
	 *@param[in]weldIOType 焊接IO类型(0-控制箱IO；1-扩展IO)
	 *@param[in]arcNum 焊机配置文件编号
	 *@param[in]weldTimeout 起/收弧超时时间
	 *@param[in]isWeave 是否摆动
	 *@param[in]weaveNum 摆焊参数配置编号
	 *@param[in]tool 工具号
	 *@param[in]user 工件号
	 *@param[in]vel 速度百分比，范围[0~100]
	 *@param[in]acc 加速度百分比，范围[0~100],暂不开放
	 *@param[in]ovl 速度缩放因子，范围[0~100]
	 *@param[in]blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 *@param[in]epos 扩展轴位置，单位mm
 	 *@param[in]search 0-不焊丝寻位，1-焊丝寻位
	 *@param[in]offset_flag 0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 *@param[in]offset_pos 位姿偏移量
	 *@return 错误码
	 */
	errno_t SegmentWeldStart(DescPose *startDesePos, DescPose *endDesePos, JointPos *startJPos, JointPos *endJPos,
							 double weldLength, double noWeldLength, int weldIOType, int arcNum, int weldTimeout,
							 bool isWeave, int weaveNum, int tool, int user, float vel, float acc, float ovl, float blendR,
							 ExaxisPos *epos, uint8_t search, uint8_t offset_flag, DescPose *offset_pos);

	/**
	 * @brief 初始化日志参数;
	 * @param output_model：输出模式，0-直接输出；1-缓冲输出；2-异步输出;
	 * @param file_path: 文件保存路径+名称，,长度上限256，名称必须是xxx.log的形式，比如/home/fr/linux/fairino.log;
	 * @param file_num：滚动存储的文件数量，1~20个.单个文件上限50M;
	 * @return errno_t 错误码;
	 */
	errno_t LoggerInit(int output_model = 0, std::string file_path = "", int file_num = 5);

	/**
	 * @brief 设置日志过滤等级;
	 * @param lvl: 过滤等级值，值越小输出日志越少，默认值是1. 1-error, 2-warnning, 3-inform, 4-debug;
	 */
	void SetLoggerLevel(int lvl = 1);

	/**
	 * @brief 下载Lua文件
	 * @param [in] fileName 要下载的lua文件名“test.lua”
	 * @param [in] savePath 保存文件本地路径“D://Down/”
	 * @return 错误码
	 */
	errno_t LuaDownLoad(std::string fileName, std::string savePath);

	/**
	 * @brief 上传Lua文件
	 * @param [in] filePath 本地lua文件路径名
	 * @return 错误码
	 */
	errno_t LuaUpload(std::string filePath);

	/**
	 * @brief 上传Lua文件
	 * @param [in] filePath 本地lua文件路径名
	 * @param [in] luaFormatErrStr lua文件校验错误信息
	 * @return 错误码
	 */
	errno_t LuaUpload(std::string filePath, std::string& luaFormatErrStr);

	/**
	 * @brief 删除Lua文件
	 * @param [in] fileName 要删除的lua文件名“test.lua”
	 * @return 错误码
	 */
	errno_t LuaDelete(std::string fileName);

	/**
	 * @brief 获取当前所有lua文件名称
	 * @param [out] luaNames lua文件名列表
	 * @return 错误码
	 */
	errno_t GetLuaList(std::list<std::string>* luaNames);

	/**
	 * @brief 设置485扩展轴参数
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] servoCompany 伺服驱动器厂商，1-戴纳泰克
	 * @param [in] servoModel 伺服驱动器型号，1-FD100-750C
	 * @param [in] servoSoftVersion 伺服驱动器软件版本，1-V1.0
	 * @param [in] servoResolution 编码器分辨率
	 * @param [in] axisMechTransRatio 机械传动比
	 * @return 错误码
	 */
	errno_t AuxServoSetParam(int servoId, int servoCompany, int servoModel,
							 int servoSoftVersion, int servoResolution, double axisMechTransRatio);
	/**
	 * @brief 获取485扩展轴配置参数
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [out] servoCompany 伺服驱动器厂商，1-戴纳泰克
	 * @param [out] servoModel 伺服驱动器型号，1-FD100-750C
	 * @param [out] servoSoftVersion 伺服驱动器软件版本，1-V1.0
	 * @param [out] servoResolution 编码器分辨率
	 * @param [out] axisMechTransRatio 机械传动比
	 * @return 错误码
	 */
	errno_t AuxServoGetParam(int servoId, int* servoCompany, int* servoModel,
                                  int* servoSoftVersion, int* servoResolution, double* axisMechTransRatio);

	/**
	 * @brief 设置485扩展轴使能/去使能
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] status 使能状态，0-去使能， 1-使能
	 * @return 错误码
	 */
	errno_t AuxServoEnable(int servoId, int status);

	/**
	 * @brief 设置485扩展轴控制模式
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] mode 控制模式，0-位置模式，1-速度模式
	 * @return 错误码
	 */
	errno_t AuxServoSetControlMode(int servoId, int mode);
	/**
	 * @brief 设置485扩展轴目标位置(位置模式)
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] pos 目标位置，mm或°
	 * @param [in] speed 目标速度，mm/s或°/s
	 * @param [in] acc 加速度百分比[0-100]
	 * @return 错误码
	 */
	errno_t AuxServoSetTargetPos(int servoId, double pos, double speed, double acc = 100.0);

	/**
	 * @brief 设置485扩展轴目标速度(速度模式)
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] speed 目标速度，mm/s或°/s
	 * @param [in] acc 加速度百分比[0-100]
	 * @return 错误码
	 */
	errno_t AuxServoSetTargetSpeed(int servoId, double speed, double acc = 100.0);

	/**
	 * @brief 设置485扩展轴目标转矩(力矩模式)
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] torque 目标力矩，Nm
	 * @return 错误码
	 */
	errno_t AuxServoSetTargetTorque(int servoId, double torque);

	/**
	 * @brief 设置485扩展轴回零
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [in] mode 回零模式，0-当前位置回零；1-限位回零
	 * @param [in] searchVel 回零速度，mm/s或°/s
	 * @param [in] latchVel 箍位速度，mm/s或°/s
	 * @param [in] acc 加速度百分比[0-100]
	 * @return 错误码
	 */
	errno_t AuxServoHoming(int servoId, int mode, double searchVel, double latchVel, double acc = 100.0);

	/**
	 * @brief 清除485扩展轴错误信息
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @return 错误码
	 */
	errno_t AuxServoClearError(int servoId);

	/**
	 * @brief 获取485扩展轴伺服状态
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @param [out] servoErrCode 伺服驱动器故障码
	 * @param [out] servoState 伺服驱动器状态[十进制数转为二进制，bit0-bit5：伺服使能-伺服运行-正限位触发-负限位触发-定位完成-回零完成]
	 * @param [out] servoPos 伺服当前位置 mm或°
	 * @param [out] servoSpeed 伺服当前速度 mm/s或°/s
	 * @param [out] servoTorque 伺服当前转矩Nm
	 * @return 错误码
	 */
	errno_t AuxServoGetStatus(int servoId, int* servoErrCode, int* servoState, double* servoPos,
                                   double* servoSpeed, double* servoTorque);

	/**
	 * @brief 设置状态反馈中485扩展轴数据轴号
	 * @param [in] servoId 伺服驱动器ID，范围[1-16],对应从站ID
	 * @return 错误码
	 */
	errno_t AuxServosetStatusID(int servoId);

	/**
	 * @brief 获取机器人实时状态结构体
	 * @param [out] pkg 机器人实时状态结构体
	 * @return 错误码
	 */
	errno_t GetRobotRealTimeState(ROBOT_STATE_PKG *pkg);
	/**
	 * @brief 设置机器人外设协议
	 * @param [out] protocol 机器人外设协议号 4096-扩展轴控制卡；4097-ModbusSlave；4098-ModbusMaster
	 * @return 错误码
	 */
	errno_t GetExDevProtocol(int *protocol);

	/**
	 * @brief 获取机器人外设协议
	 * @param [in] protocol 机器人外设协议号 4096-扩展轴控制卡；4097-ModbusSlave；4098-ModbusMaster
	 * @return 错误码
	 */
	errno_t SetExDevProtocol(int protocol);

	/**
	 * @brief 设置机器人加速度
	 * @param [in] acc 机器人加速度百分比
	 * @return 错误码
	 */
	errno_t SetOaccScale(double acc);

	/**
	 * @brief 控制箱AO飞拍开始
	 * @param [in] AONum 控制箱AO编号
	 * @param [in] maxTCPSpeed 最大TCP速度值[1-5000mm/s]，默认1000
	 * @param [in] maxAOPercent 最大TCP速度值对应的AO百分比，默认100%
	 * @param [in] zeroZoneCmp 死区补偿值AO百分比，整形，默认为20%，范围[0-100]
	 * @return 错误码
	 */
	errno_t MoveAOStart(int AONum, int maxTCPSpeed, int maxAOPercent, int zeroZoneCmp);

	/**
	 * @brief 控制箱AO飞拍停止
	 * @return 错误码
	 */
	errno_t MoveAOStop();

	/**
	 * @brief 末端AO飞拍开始
	 * @param [in] AONum 末端AO编号
	 * @param [in] maxTCPSpeed 最大TCP速度值[1-5000mm/s]，默认1000
	 * @param [in] maxAOPercent 最大TCP速度值对应的AO百分比，默认100%
	 * @param [in] zeroZoneCmp 死区补偿值AO百分比，整形，默认为20%，范围[0-100]
	 * @return 错误码
	 */
	errno_t MoveToolAOStart(int AONum, int maxTCPSpeed, int maxAOPercent, int zeroZoneCmp);

	/**
	 * @brief 末端AO飞拍停止
	 * @return 错误码
	 */
	errno_t MoveToolAOStop();

	/**
	* @brief UDP扩展轴通讯参数配置
	* @param [in] ip PLC IP地址
	* @param [in] port	端口号
	* @param [in] period	通讯周期(ms，默认为2，请勿修改此参数)
	* @param [in] lossPkgTime	丢包检测时间(ms)
	* @param [in] lossPkgNum	丢包次数
	* @param [in] disconnectTime	通讯断开确认时长
	* @param [in] reconnectEnable	通讯断开自动重连使能 0-不使能 1-使能
	* @param [in] reconnectPeriod	重连周期间隔(ms)
	* @param [in] reconnectNum	重连次数
	* @param [in] selfConnect 断电重启是否自动建立连接；0-不建立连接；1-建立连接
	* @return 错误码
	*/
	errno_t ExtDevSetUDPComParam(std::string ip, int port, int period, int lossPkgTime, int lossPkgNum, int disconnectTime, int reconnectEnable, int reconnectPeriod, int reconnectNum, int selfConnect = 1);

	/**
	 * @brief 获取UDP扩展轴通讯参数
	 * @param [out] ip PLC IP地址
	 * @param [out] port	端口号
	 * @param [out] period	通讯周期(ms，默认为2，请勿修改此参数)
	 * @param [out] lossPkgTime	丢包检测时间(ms)
	 * @param [out] lossPkgNum	丢包次数
	 * @param [out] disconnectTime	通讯断开确认时长
	 * @param [out] reconnectEnable	通讯断开自动重连使能 0-不使能 1-使能
	 * @param [out] reconnectPeriod	重连周期间隔(ms)
	 * @param [out] reconnectNum	重连次数
	 * @param [out] selfStart 重启控制箱后是否自动重连；0-不重连；1-重连
	 * @return 错误码
	 */
	errno_t ExtDevGetUDPComParam(std::string& ip, int& port, int& period, int& lossPkgTime, int& lossPkgNum, int& disconnectTime, int& reconnectEnable, int& reconnectPeriod, int& reconnectNum, int& selfConnect);

	/**
	* @brief 加载UDP通信
	* @return 错误码
	*/
	errno_t ExtDevLoadUDPDriver();

	/**
	 * @brief 卸载UDP通信
	 * @return 错误码
	 */
	errno_t ExtDevUnloadUDPDriver();

	/**
	 * @brief UDP扩展轴回零
	 * @param [in] axisID 轴号[1-4]
	 * @param [in] mode 回零方式
	 * @param [in] searchVel 寻零速度(mm/s)
	 * @param [in] latchVel 寻零箍位速度(mm/s)
	 * @return 错误码
	 */
	errno_t ExtAxisSetHoming(int axisID, int mode, double searchVel, double latchVel);

	/**
	 * @brief UDP扩展轴点动开始
	 * @param [in] axisID 轴号[1-4]
	 * @param [in] direction 转动方向 0-反向；1-正向
	 * @param [in] vel 速度(mm/s)
	 * @param [in] acc (加速度 mm/s2)
	 * @param [in] maxDistance 最大点动距离
	 * @return 错误码
	 */
	errno_t ExtAxisStartJog(int axisID, int direction, double vel, double acc, double maxDistance);

	/**
	 * @brief UDP扩展轴点动停止
	 * @param [in] axisID 轴号[1-4]
	 * @return 错误码
	 */
	errno_t ExtAxisStopJog(int axisID);

	/**
	 * @brief UDP扩展轴使能
	 * @param [in] axisID 轴号[1-4]
	 * @param [in] status 0-去使能；1-使能
	 * @return 错误码
	 */
	errno_t ExtAxisServoOn(int axisID, int status);

	/**
	 * @brief UDP扩展轴运动
	 * @param [in] pos 目标位置
	 * @param [in] ovl 速度百分比
	 * @param [in] blend 平滑参数(mm或ms)
	 * @return 错误码
	 */
	errno_t ExtAxisMove(ExaxisPos pos, double ovl, double blend = -1);

	/**
	 * @brief 设置扩展DO
	 * @param [in] DONum DO编号
	 * @param [in] bOpen 开关 true-开；false-关
	 * @param [in] smooth 是否平滑
	 * @param [in] block 是否阻塞
	 * @return 错误码
	 */
	errno_t SetAuxDO(int DONum, bool bOpen, bool smooth, bool block);

	/**
	 * @brief 设置扩展AO
	 * @param [in] AONum AO编号
	 * @param [in] value 模拟量值百分比
	 * @param [in] block 是否阻塞
	 * @return 错误码
	 */
	errno_t SetAuxAO(int AONum, double value, bool block);

	/**
	 * @brief 设置扩展DI输入滤波时间
	 * @param [in] filterTime 滤波时间(ms)
	 * @return 错误码
	 */
	errno_t SetAuxDIFilterTime(int filterTime);

	/**
	 * @brief 设置扩展AI输入滤波时间
	 * @param [in] AONum AO编号
	 * @param [in] filterTime 滤波时间(ms)
	 * @return 错误码
	 */
	errno_t SetAuxAIFilterTime(int AONum, int filterTime);

	/**
	 * @brief 等待扩展DI输入
	 * @param [in] DINum DI编号
	 * @param [in] bOpen 开关 0-关；1-开
	 * @param [in] time 最大等待时间(ms)
	 * @param [in] errorAlarm 是否继续运动
	 * @return 错误码
	 */
	errno_t WaitAuxDI(int DINum, bool bOpen, int time, bool errorAlarm);

	/**
	 * @brief 等待扩展AI输入
	 * @param [in] AINum AI编号
	 * @param [in] sign 0-大于；1-小于
	 * @param [in] value AI值
	 * @param [in] time 最大等待时间(ms)
	 * @param [in] errorAlarm 是否继续运动
	 * @return 错误码
	 */
	errno_t WaitAuxAI(int AINum, int sign, int value, int time, bool errorAlarm);

	/**
	 * @brief 获取扩展DI值
	 * @param [in] DINum DI编号
	 * @param [in] isNoBlock 是否阻塞
	 * @param [out] isOpen 0-关；1-开
	 * @return 错误码
	 */
	errno_t GetAuxDI(int DINum, bool isNoBlock, bool &isOpen);

	/**
	 * @brief 获取扩展AI值
	 * @param [in] AINum AI编号
	 * @param [in] isNoBlock 是否阻塞
	 * @param [in] value 输入值
	 * @return 错误码
	 */
	errno_t GetAuxAI(int AINum, bool isNoBlock, int &value);

	/**
	 * @brief UDP扩展轴通信异常断开后恢复连接
	 * @return 错误码
	 */
	errno_t ExtDevUDPClientComReset();

	/**
	 * @brief UDP扩展轴通信异常断开后关闭通讯
	 * @return 错误码
	 */
	errno_t ExtDevUDPClientComClose();

	/**
	 * @brief UDP扩展轴参数配置
	 * @param [in] axisID 扩展轴号[1-4]
	 * @param [in] axisType 扩展轴类型 0-平移；1-旋转
	 * @param [in] axisDirection 扩展轴方向 0-正向；1-方向
	 * @param [in] axisMax 扩展轴最大位置 mm
	 * @param [in] axisMin 扩展轴最小位置 mm
	 * @param [in] axisVel 速度mm/s
	 * @param [in] axisAcc 加速度mm/s2
	 * @param [in] axisLead 导程mm
	 * @param [in] encResolution 编码器分辨率
	 * @param [in] axisOffect焊缝起始点扩展轴偏移量
	 * @param [in] axisCompany 驱动器厂家 1-禾川；2-汇川；3-松下
	 * @param [in] axisModel 驱动器型号 1-禾川-SV-XD3EA040L-E，2-禾川-SV-X2EA150A-A，1-汇川-SV620PT5R4I，1-松下-MADLN15SG，2-松下-MSDLN25SG，3-松下-MCDLN35SG
	 * @param [in] axisEncType 编码器类型  0-增量；1-绝对值
	 * @return 错误码
	 */
	errno_t ExtAxisParamConfig(int axisID, int axisType, int axisDirection, double axisMax, double axisMin, double axisVel, double axisAcc, double axisLead, int encResolution, double axisOffect, int axisCompany, int axisModel, int axisEncType);

	/**
	 * @brief UDP扩展轴参数获取
	 * @param [in] axisID 扩展轴号[1-4]
	 * @param [out] axisType 扩展轴类型 0-平移；1-旋转
	 * @param [out] axisDirection 扩展轴方向 0-正向；1-方向
	 * @param [out] axisMax 扩展轴最大位置 mm
	 * @param [out] axisMin 扩展轴最小位置 mm
	 * @param [out] axisVel 速度mm/s
	 * @param [out] axisAcc 加速度mm/s2
	 * @param [out] axisLead 导程mm
	 * @param [out] encResolution 编码器分辨率
	 * @param [out] axisOffect焊缝起始点扩展轴偏移量
	 * @param [out] axisCompany 驱动器厂家 1-禾川；2-汇川；3-松下
	 * @param [out] axisModel 驱动器型号 1-禾川-SV-XD3EA040L-E，2-禾川-SV-X2EA150A-A，1-汇川-SV620PT5R4I，1-松下-MADLN15SG，2-松下-MSDLN25SG，3-松下-MCDLN35SG
	 * @param [out] axisEncType 编码器类型  0-增量；1-绝对值
	 * @return 错误码
	 */
	errno_t ExtAxisGetParamConfig(int axisID, int& axisType, int& axisDirection, double& axisMax, double& axisMin, double& axisVel, double& axisAcc, double& axisLead, int& encResolution, double& axisOffect, int& axisCompany, int& axisModel, int& axisEncType);


	/**
	 * @brief 获取扩展轴驱动器配置信息  -- 接口失效，暂时注释 2024.06.05
	 * @param [in] axisId 轴号[1-4]
	 * @param [out] axisCompany 驱动器厂家 1-禾川；2-汇川；3-松下
	 * @param [out] axisModel 驱动器型号 1-禾川-SV-XD3EA040L-E，2-禾川-SV-X2EA150A-A，1-汇川-SV620PT5R4I，1-松下-MADLN15SG，2-松下-MSDLN25SG，3-松下-MCDLN35SG
	 * @param [out] axisEncType 编码器类型  0-增量；1-绝对值
	 * @return 错误码
	 */
	 //errno_t GetExAxisDriverConfig(int axisId, int &axisCompany, int &axisModel, int &axisEncType);

	/**
	 * @brief 设置扩展机器人相对扩展轴位置
	 * @param [in] installType 0-机器人安装在外部轴上，1-机器人安装在外部轴外
	 * @return 错误码
	 */
	 errno_t SetRobotPosToAxis(int installType);

	/**
	 * @brief 设置扩展轴系统DH参数配置
	 * @param [in]  axisConfig 外部轴构型，0-单自由度直线滑轨，1-两自由度L型变位机，2-三自由度，3-四自由度，4-单自由度变位机
	 * @param [in]  axisDHd1 外部轴DH参数d1 mm
	 * @param [in]  axisDHd2 外部轴DH参数d2 mm
	 * @param [in]  axisDHd3 外部轴DH参数d3 mm
	 * @param [in]  axisDHd4 外部轴DH参数d4 mm
	 * @param [in]  axisDHa1 外部轴DH参数11 mm
	 * @param [in]  axisDHa2 外部轴DH参数a2 mm
	 * @param [in]  axisDHa3 外部轴DH参数a3 mm
	 * @param [in]  axisDHa4 外部轴DH参数a4 mm
	 * @return 错误码
	 */
	 errno_t SetAxisDHParaConfig(int axisConfig, double axisDHd1, double axisDHd2, double axisDHd3, double axisDHd4, double axisDHa1, double axisDHa2, double axisDHa3, double axisDHa4);

	/**
	 * @brief 设置扩展轴坐标系参考点-四点法
	 * @param [in]  pointNum 点编号[1-4]
	 * @return 错误码
	 */
	 errno_t ExtAxisSetRefPoint(int pointNum);

	/**
	 * @brief 计算扩展轴坐标系-四点法
	 * @param [out]  coord 坐标系值
	 * @return 错误码
	 */
	 errno_t ExtAxisComputeECoordSys(DescPose& coord);

	 /**
	  * @brief 应用扩展轴坐标系
	  * @param [in]  axisCoordNum 扩展轴号；bit0-bit3对应扩展轴1-扩展轴4；如应用扩展轴[1，2]，axisCoordNum值为3
	  * @param [in]  toolNum 扩展轴坐标系编号
	  * @param [in]  coord 坐标系值
	  * @param [in]  calibFlag 标定标志 0-否，1-是
	  * @return 错误码
	  */
	 errno_t ExtAxisActiveECoordSys(int axisCoordNum, int toolNum, DescPose coord, int calibFlag);

	 /**
	 * @brief 设置标定参考点在变位机末端坐标系下位姿
	 * @param [in] pos 位姿值
	 * @return 错误码
	 */
	 errno_t SetRefPointInExAxisEnd(DescPose pos);

	 /**
	 * @brief 变位机坐标系参考点设置
	 * @param [in]  pointNum 点编号[1-4]
	 * @return 错误码
	 */
	 errno_t PositionorSetRefPoint(int pointNum);

	 /**
	 * @brief 变位机坐标系计算-四点法
	 * @param [out]  coord 坐标系值
	 * @return 错误码
	 */
	 errno_t PositionorComputeECoordSys(DescPose& coord);

	/**
	 * @brief  UDP扩展轴与机器人关节运动同步运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] blendT [-1.0]-运动到位(阻塞)，[0~500.0]-平滑时间(非阻塞)，单位ms
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	 errno_t ExtAxisSyncMoveJ(JointPos joint_pos, DescPose desc_pos, int tool, int user, float vel, float acc, float ovl, ExaxisPos epos, float blendT, uint8_t offset_flag, DescPose offset_pos);

	 /**
	 * @brief  UDP扩展轴与机器人关节运动同步运动 (重载函数 不需要输入笛卡尔位置)
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] blendT [-1.0]-运动到位(阻塞)，[0~500.0]-平滑时间(非阻塞)，单位ms
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	 errno_t ExtAxisSyncMoveJ(JointPos joint_pos, int tool, int user, float vel, float acc, float ovl, ExaxisPos epos, float blendT, uint8_t offset_flag, DescPose offset_pos);

	/**
	 * @brief  UDP扩展轴与机器人直线运动同步运动
	 * @param  [in] joint_pos  目标关节位置,单位deg
	 * @param  [in] desc_pos   目标笛卡尔位姿
	 * @param  [in] tool  工具坐标号，范围[0~14]
	 * @param  [in] user  工件坐标号，范围[0~14]
	 * @param  [in] vel  速度百分比，范围[0~100]
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] epos  扩展轴位置，单位mm
	 * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos  位姿偏移量
	 * @return  错误码
	 */
	 errno_t ExtAxisSyncMoveL(JointPos joint_pos, DescPose desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, ExaxisPos epos, uint8_t offset_flag, DescPose offset_pos);

	 /**
	  * @brief  UDP扩展轴与机器人直线运动同步运动 (重载函数 不需要输入关节位置)
	  * @param  [in] desc_pos   目标笛卡尔位姿
	  * @param  [in] tool  工具坐标号，范围[0~14]
	  * @param  [in] user  工件坐标号，范围[0~14]
	  * @param  [in] vel  速度百分比，范围[0~100]
	  * @param  [in] acc  加速度百分比，范围[0~100],暂不开放
	  * @param  [in] ovl  速度缩放因子，范围[0~100]
	  * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	  * @param  [in] epos  扩展轴位置，单位mm
	  * @param  [in] offset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	  * @param  [in] offset_pos  位姿偏移量
	  * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	  * @return  错误码
	  */
	 errno_t ExtAxisSyncMoveL(DescPose desc_pos, int tool, int user, float vel, float acc, float ovl, float blendR, ExaxisPos epos, uint8_t offset_flag, DescPose offset_pos, int config = -1);

	 /**
	  * @brief  UDP扩展轴与机器人圆弧运动同步运动
	  * @param  [in] joint_pos_p  路径点关节位置,单位deg
	  * @param  [in] desc_pos_p   路径点笛卡尔位姿
	  * @param  [in] ptool  工具坐标号，范围[0~14]
	  * @param  [in] puser  工件坐标号，范围[0~14]
	  * @param  [in] pvel  速度百分比，范围[0~100]
	  * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	  * @param  [in] epos_p  扩展轴位置，单位mm
	  * @param  [in] poffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	  * @param  [in] offset_pos_p  位姿偏移量
	  * @param  [in] joint_pos_t  目标点关节位置,单位deg
	  * @param  [in] desc_pos_t   目标点笛卡尔位姿
	  * @param  [in] ttool  工具坐标号，范围[0~14]
	  * @param  [in] tuser  工件坐标号，范围[0~14]
	  * @param  [in] tvel  速度百分比，范围[0~100]
	  * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	  * @param  [in] epos_t  扩展轴位置，单位mm
	  * @param  [in] toffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	  * @param  [in] offset_pos_t  位姿偏移量
	  * @param  [in] ovl  速度缩放因子，范围[0~100]
	  * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	  * @return  错误码
	  */
	 errno_t ExtAxisSyncMoveC(JointPos joint_pos_p, DescPose desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos epos_p, uint8_t poffset_flag, DescPose offset_pos_p, JointPos joint_pos_t, DescPose desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos epos_t, uint8_t toffset_flag, DescPose offset_pos_t, float ovl, float blendR);
	
	 /**
	 * @brief  UDP扩展轴与机器人圆弧运动同步运动 (重载函数 不需要输入关节位置)
	 * @param  [in] desc_pos_p   路径点笛卡尔位姿
	 * @param  [in] ptool  工具坐标号，范围[0~14]
	 * @param  [in] puser  工件坐标号，范围[0~14]
	 * @param  [in] pvel  速度百分比，范围[0~100]
	 * @param  [in] pacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_p  扩展轴位置，单位mm
	 * @param  [in] poffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_p  位姿偏移量
	 * @param  [in] desc_pos_t   目标点笛卡尔位姿
	 * @param  [in] ttool  工具坐标号，范围[0~14]
	 * @param  [in] tuser  工件坐标号，范围[0~14]
	 * @param  [in] tvel  速度百分比，范围[0~100]
	 * @param  [in] tacc  加速度百分比，范围[0~100],暂不开放
	 * @param  [in] epos_t  扩展轴位置，单位mm
	 * @param  [in] toffset_flag  0-不偏移，1-基坐标系/工件坐标系下偏移，2-工具坐标系下偏移
	 * @param  [in] offset_pos_t  位姿偏移量
	 * @param  [in] ovl  速度缩放因子，范围[0~100]
	 * @param  [in] blendR [-1.0]-运动到位(阻塞)，[0~1000.0]-平滑半径(非阻塞)，单位mm
	 * @param  [in] config 逆解关节空间配置，[-1]-参考当前关节位置解算，[0~7]-依据特定关节空间配置求解
	 * @return  错误码
	 */
	 errno_t ExtAxisSyncMoveC(DescPose desc_pos_p, int ptool, int puser, float pvel, float pacc, ExaxisPos epos_p, uint8_t poffset_flag, DescPose offset_pos_p, DescPose desc_pos_t, int ttool, int tuser, float tvel, float tacc, ExaxisPos epos_t, uint8_t toffset_flag, DescPose offset_pos_t, float ovl, float blendR, int config = -1);


	/**
	* @brief  焊丝寻位开始
	* @param  [in] refPos  1-基准点 2-接触点
	* @param  [in] searchVel   寻位速度 %
	* @param  [in] searchDis  寻位距离 mm
	* @param  [in] autoBackFlag 自动返回标志，0-不自动；-自动
	* @param  [in] autoBackVel  自动返回速度 %
	* @param  [in] autoBackDis  自动返回距离 mm
	* @param  [in] offectFlag  1-带偏移量寻位；2-示教点寻位
	* @return  错误码
	*/
	 errno_t WireSearchStart(int refPos, float searchVel, int searchDis, int autoBackFlag, float autoBackVel, int autoBackDis, int offectFlag);

	 /**
	  * @brief  焊丝寻位结束
	  * @param  [in] refPos  1-基准点 2-接触点
	  * @param  [in] searchVel   寻位速度 %
	  * @param  [in] searchDis  寻位距离 mm
	  * @param  [in] autoBackFlag 自动返回标志，0-不自动；-自动
	  * @param  [in] autoBackVel  自动返回速度 %
	  * @param  [in] autoBackDis  自动返回距离 mm
	  * @param  [in] offectFlag  1-带偏移量寻位；2-示教点寻位
	  * @return  错误码
	  */
	 errno_t WireSearchEnd(int refPos, float searchVel, int searchDis, int autoBackFlag, float autoBackVel, int autoBackDis, int offectFlag);

	 /**
	  * @brief  计算焊丝寻位偏移量
	  * @param  [in] seamType  焊缝类型
	  * @param  [in] method   计算方法
	  * @param  [in] varNameRef 基准点1-6，“#”表示无点变量
	  * @param  [in] varNameRes 接触点1-6，“#”表示无点变量
	  * @param  [out] offectFlag 0-偏移量直接叠加到指令点；1-偏移量需要对指令点进行坐标变换
	  * @param  [out] offect 偏移位姿[x, y, z, a, b, c]
	  * @return  错误码
	  */
	 errno_t GetWireSearchOffset(int seamType, int method, std::vector<std::string> varNameRef, std::vector<std::string> varNameRes, int& offectFlag, DescPose& offect);

	 /**
	  * @brief  等待焊丝寻位完成
	  * @return  错误码
	  */
	 errno_t WireSearchWait(std::string varName);

	 /**
	  * @brief  焊丝寻位接触点写入数据库
	  * @param  [in] varName  接触点名称 “RES0” ~ “RES99”
	  * @param  [in] pos  接触点数据[x, y, x, a, b, c]
	  * @return  错误码
	  */
	 errno_t SetPointToDatabase(std::string varName, DescPose pos);
	
	 /**
	  * @brief  电弧跟踪控制
	  * @param  [in] flag 开关，0-关；1-开[0-1]
	  * @param  [in] dalayTime 滞后时间，单位ms[>=0]
	  * @param  [in] isLeftRight 左右偏差补偿[0-1]
	  * @param  [in] klr 左右调节系数(灵敏度);
	  * @param  [in] tStartLr 左右开始补偿时间cyc[>=3]
	  * @param  [in] stepMaxLr 左右每次最大补偿量 mm[>0]
	  * @param  [in] sumMaxLr 左右总计最大补偿量 mm[>0]
	  * @param  [in] isUpLow 上下偏差补偿[0-1]
	  * @param  [in] kud 上下调节系数(灵敏度);
	  * @param  [in] tStartUd 上下开始补偿时间cyc[>=3]
	  * @param  [in] stepMaxUd 上下每次最大补偿量 mm[>=(referSampleStartUd + referSampleCountUd)]
	  * @param  [in] sumMaxUd 上下总计最大补偿量 [>0]
	  * @param  [in] axisSelect 上下坐标系选择，0-摆动；1-工具；2-基座[0-2]
	  * @param  [in] referenceType 上下基准电流设定方式，0-反馈；1-常数[0-1]
	  * @param  [in] referSampleStartUd 上下基准电流采样开始计数(反馈);[>=3]
	  * @param  [in] referSampleCountUd 上下基准电流采样循环计数(反馈);[>0]
	  * @param  [in] referenceCurrent 上下基准电流mA[>0]
	  * @param  [in] offsetType 偏置跟踪类型，0-不偏置；1-采样；2-百分比[0-2]
	  * @param  [in] offsetParameter 偏置参数；采样(偏置采样开始时间，默认采一周期)[>=3]；百分比(偏置百分比[-100 ~ 100])
	  * @return  错误码
	  */
	 errno_t ArcWeldTraceControl(int flag, double delaytime, int isLeftRight, double klr, double tStartLr, double stepMaxLr, double sumMaxLr, int isUpLow, double kud, double tStartUd, double stepMaxUd, double sumMaxUd, int axisSelect, int referenceType, double referSampleStartUd, double referSampleCountUd, double referenceCurrent, int offsetType = 0, int offsetParameter = 0);


	 /**
	  * @brief  设置电弧跟踪输入信号端口
	  * @param  [in] channel 电弧跟踪AI通带选择,[0-3]
	  * @return  错误码
	  */
	 errno_t ArcWeldTraceExtAIChannelConfig(int channel);

	 /**
	  * @brief  力传感器辅助拖动
	  * @param  [in] status 控制状态，0-关闭；1-开启
	  * @param  [in] asaptiveFlag 自适应开启标志，0-关闭；1-开启
	  * @param  [in] interfereDragFlag 干涉区拖动标志，0-关闭；1-开启
	  * @param  [in] ingularityConstraintsFlag 奇异点策略，0-规避；1-穿越
	  * @param  [in] M 惯性系数
	  * @param  [in] B 阻尼系数
	  * @param  [in] K 刚度系数
	  * @param  [in] F 拖动六维力阈值
	  * @param  [in] Fmax 最大拖动力限制
	  * @param  [in] Vmax 最大关节速度限制
	  * @return  错误码
	  */
	 errno_t EndForceDragControl(int status, int asaptiveFlag, int interfereDragFlag, int ingularityConstraintsFlag, std::vector<double> M, std::vector<double> B, std::vector<double> K, std::vector<double> F, double Fmax, double Vmax);

	 /**
	  * @brief  力传感器辅助拖动
	  * @param  [in] status 控制状态，0-关闭；1-开启
	  * @param  [in] asaptiveFlag 自适应开启标志，0-关闭；1-开启
	  * @param  [in] interfereDragFlag 干涉区拖动标志，0-关闭；1-开启
	  * @param  [in] ingularityConstraintsFlag 奇异点策略，0-规避；1-穿越
	  * @param  [in] forceCollisionFlag 辅助拖动时机器人碰撞检测标志；0-关闭；1-开启
	  * @param  [in] M 惯性系数
	  * @param  [in] B 阻尼系数
	  * @param  [in] K 刚度系数
	  * @param  [in] F 拖动六维力阈值
	  * @param  [in] Fmax 最大拖动力限制
	  * @param  [in] Vmax 最大关节速度限制
	  * @return  错误码
	  */
	 errno_t EndForceDragControl(int status, int asaptiveFlag, int interfereDragFlag, int ingularityConstraintsFlag, int forceCollisionFlag, std::vector<double> M, std::vector<double> B, std::vector<double> K, std::vector<double> F, double Fmax, double Vmax);


	 /**
	  * @brief  报错清除后力传感器自动开启
	  * @param  [in] status 控制状态，0-关闭；1-开启
	  * @return  错误码
	  */
	 errno_t SetForceSensorDragAutoFlag(int status);


	 /**
	  * @brief  设置六维力和关节阻抗混合拖动开关及参数
	  * @param  [in] status 控制状态，0-关闭；1-开启
	  * @param  [in] impedanceFlag 阻抗开启标志，0-关闭；1-开启
	  * @param  [in] lamdeDain 拖动增益
	  * @param  [in] KGain 刚度增益
	  * @param  [in] BGain 阻尼增益
	  * @param  [in] dragMaxTcpVel 拖动末端最大线速度限制
      * @param  [in] dragMaxTcpOriVel 拖动末端最大角速度限制
	  * @return  错误码
	  */
	 errno_t ForceAndJointImpedanceStartStop(int status, int impedanceFlag, std::vector<double> lamdeDain, std::vector<double> KGain, std::vector<double> BGain, double dragMaxTcpVel, double dragMaxTcpOriVel);

	 /**
	  * @brief  获取力传感器拖动开关状态
	  * @param  [out] dragState 力传感器辅助拖动控制状态，0-关闭；1-开启
	  * @param  [out] sixDimensionalDragState 六维力辅助拖动控制状态，0-关闭；1-开启
	  * @return  错误码
	  */
	 errno_t GetForceAndTorqueDragState(int& dragState, int& sixDimensionalDragState);

	 /**
	  * @brief  设置力传感器下负载重量
	  * @param  [in] weight 负载重量 kg
	  * @return  错误码
	  */
	 errno_t SetForceSensorPayload(double weight);

	 /**
	  * @brief  设置力传感器下负载质心
	  * @param  [in] x 负载质心x mm
	  * @param  [in] y 负载质心y mm
	  * @param  [in] z 负载质心z mm
	  * @return  错误码
	  */
	 errno_t SetForceSensorPayloadCog(double x, double y, double z);

	 /**
	  * @brief  获取力传感器下负载重量
	  * @param  [in] weight 负载重量 kg
	  * @return  错误码
	  */
	 errno_t GetForceSensorPayload(double& weight);

	 /**
	  * @brief  获取力传感器下负载质心
	  * @param  [out] x 负载质心x mm
	  * @param  [out] y 负载质心y mm
	  * @param  [out] z 负载质心z mm
	  * @return  错误码
	  */
	 errno_t GetForceSensorPayloadCog(double& x, double& y, double& z);

	 /**
	  * @brief  力传感器自动校零
	  * @param  [out] weight 传感器质量 kg
	  * @param  [out] pos 传感器质心 mm
	  * @return  错误码
	  */
	 errno_t ForceSensorAutoComputeLoad(double& weight, DescTran& pos);
	
	 /**
	  * @brief  传感器自动校零数据记录
	  * @param  [in] recordCount 记录数据个数 1-3
	  * @return  错误码
	  */
	 errno_t ForceSensorSetSaveDataFlag(int recordCount);

	 /**
	  * @brief  传感器自动校零计算
	  * @param  [out] weight 传感器质量 kg
	  * @param  [out] pos 传感器质心 [x, y, z]
	  * @return  错误码
	  */
	 errno_t ForceSensorComputeLoad(double& weight, DescTran& pos);
	
	 /**
	  * @brief  段焊获取位置和姿态
	  * @param  [in] startPos 起始点坐标
	  * @param  [in] endPos 终止点坐标
	  * @param  [in] startDistance 焊接点至起点的长度
	  * @param  [out] weldPointDesc 焊接点的笛卡尔坐标信息
	  * @param  [out] weldPointJoint 焊接点的笛卡尔坐标信息
	  * @param  [out] tool 工具号
	  * @param  [out] user 工件号
	  * @return  错误码
	  */
	 errno_t GetSegmentWeldPoint(DescPose startPos, DescPose endPos, double startDistance, DescPose& weldPointDesc, JointPos& weldPointJoint, int& tool, int& user);

	 /**
	  * @brief  设置焊接工艺曲线参数
	  * @param  [in] id 焊接工艺编号(1-99)
	  * @param  [in] startCurrent 起弧电流(A)
	  * @param  [in] startVoltage 起弧电压(V)
	  * @param  [in] startTime 起弧时间(ms)
	  * @param  [in] weldCurrent 焊接电流(A)
	  * @param  [in] weldVoltage 焊接电压(V)
	  * @param  [in] endCurrent 收弧电流(A)
	  * @param  [in] endVoltage 收弧电压(V)
	  * @param  [in] endTime 收弧时间(ms)
	  * @return  错误码
	  */
	 errno_t WeldingSetProcessParam(int id, double startCurrent, double startVoltage, double startTime, double weldCurrent, double weldVoltage, double endCurrent, double endVoltage, double endTime);

	 /**
	  * @brief  获取焊接工艺曲线参数
	  * @param  [in] id 焊接工艺编号(1-99)
	  * @param  [out] startCurrent 起弧电流(A)
	  * @param  [out] startVoltage 起弧电压(V)
	  * @param  [out] startTime 起弧时间(ms)
	  * @param  [out] weldCurrent 焊接电流(A)
	  * @param  [out] weldVoltage 焊接电压(V)
	  * @param  [out] endCurrent 收弧电流(A)
	  * @param  [out] endVoltage 收弧电压(V)
	  * @param  [out] endTime 收弧时间(ms)
	  * @return  错误码
	  */
	 errno_t WeldingGetProcessParam(int id, double& startCurrent, double& startVoltage, double& startTime, double& weldCurrent, double& weldVoltage, double& endCurrent, double& endVoltage, double& endTime);

	/**
	* @brief  末端传感器配置
	* @param  [in] idCompany 厂商，18-JUNKONG；25-HUIDE
	* @param  [in] idDevice 类型，0-JUNKONG/RYR6T.V1.0
	* @param  [in] idSoftware 软件版本，0-J1.0/HuiDe1.0(暂未开放)
	* @param  [in] idBus 挂载位置，1-末端1号口；2-末端2号口...8-末端8号口(暂未开放)
	* @return  错误码
	*/
	errno_t AxleSensorConfig(int idCompany, int idDevice, int idSoftware, int idBus);

	 /**
	  * @brief  获取末端传感器配置
	  * @param  [out] idCompany 厂商，18-JUNKONG；25-HUIDE
	  * @param  [out] idDevice 类型，0-JUNKONG/RYR6T.V1.0
	  * @return  错误码
	  */
	errno_t AxleSensorConfigGet(int& idCompany, int& idDevice);

	 /**
	  * @brief  末端传感器激活
	  * @param  [in] actFlag 0-复位；1-激活
	  * @return  错误码
	  */
	errno_t AxleSensorActivate(int actFlag);

	 /**
	  * @brief  末端传感器寄存器写入
	  * @param  [in] devAddr  设备地址编号 0-255
	  * @param  [in] regHAddr 寄存器地址高8位
	  * @param  [in] regLAddr 寄存器地址低8位
	  * @param  [in] regNum  寄存器个数 0-255
	  * @param  [in] data1 写入寄存器数值1
	  * @param  [in] data2 写入寄存器数值2
	  * @param  [in] isNoBlock 0-阻塞；1-非阻塞
	  * @return  错误码
	  */
	errno_t AxleSensorRegWrite(int devAddr, int regHAddr, int regLAddr, int regNum, int data1, int data2, int isNoBlock);

	/**
	* @brief 设置控制箱DO停止/暂停后输出是否复位
	* @param [in] resetFlag 0-不复位；1-复位
	* @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	* @return 错误码
	*/
	errno_t SetOutputResetCtlBoxDO(int resetFlag, int reloadFlag = 0);

	 /**
	  * @brief 设置控制箱AO停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return 错误码
	  */
	errno_t SetOutputResetCtlBoxAO(int resetFlag, int reloadFlag = 0);

	 /**
	  * @brief 设置末端工具DO停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return 错误码
	  */
	errno_t SetOutputResetAxleDO(int resetFlag, int reloadFlag = 0);
	 
	 /**
	  * @brief 设置末端工具AO停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return  错误码
	  */
	errno_t SetOutputResetAxleAO(int resetFlag, int reloadFlag = 0);
	
	 /**
	  * @brief 设置扩展DO停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return  错误码
	  */
	 errno_t SetOutputResetExtDO(int resetFlag, int reloadFlag = 0);

	 /**
	  * @brief 设置扩展AO停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return  错误码
	  */
	 errno_t SetOutputResetExtAO(int resetFlag, int reloadFlag = 0);

	 /**
	  * @brief 设置SmartTool停止/暂停后输出是否复位
	  * @param [in] resetFlag  0-不复位；1-复位
	  * @param [in] reloadFlag 暂停恢复后是否重加载，0-不加载；1-加载
	  * @return  错误码
	  */
	 errno_t SetOutputResetSmartToolDO(int resetFlag, int reloadFlag = 0);
	
	 /**
	  * @brief  仿真摆动开始
	  * @param  [in] weaveNum  摆动参数编号
	  * @return  错误码
	  */
	errno_t WeaveStartSim(int weaveNum);

	 /**
	  * @brief  仿真摆动结束
	  * @param  [in] weaveNum  摆动参数编号
	  * @return  错误码
	  */
	errno_t WeaveEndSim(int weaveNum);

	 /**
	  * @brief  开始轨迹检测预警(不运动)
	  * @param  [in] weaveNum   摆动参数编号
	  * @return  错误码
	  */
	errno_t WeaveInspectStart(int weaveNum);

	 /**
	  * @brief 结束轨迹检测预警(不运动)
	  * @param  [in] weaveNum   摆动参数编号
	  * @return  错误码
	  */
	errno_t WeaveInspectEnd(int weaveNum);

	 /**
	  * @brief 扩展IO-配置焊机气体检测信号
	  * @param  [in] DONum  气体检测信号扩展DO编号
	  * @return  错误码
	  */
	errno_t SetAirControlExtDoNum(int DONum);
	
	 /**
	  * @brief 扩展IO-配置焊机起弧信号
	  * @param  [in] DONum  焊机起弧信号扩展DO编号
	  * @return  错误码
	  */
	errno_t SetArcStartExtDoNum(int DONum);

	 /**
	  * @brief 扩展IO-配置焊机反向送丝信号
	  * @param  [in] DONum  反向送丝信号扩展DO编号
	  * @return  错误码
	  */
	errno_t SetWireReverseFeedExtDoNum(int DONum);

	 /**
	  * @brief 扩展IO-配置焊机正向送丝信号
	  * @param  [in] DONum  正向送丝信号扩展DO编号
	  * @return  错误码
	  */
	errno_t SetWireForwardFeedExtDoNum(int DONum);

	 /**
	  * @brief 扩展IO-配置焊机起弧成功信号
	  * @param  [in] DINum  起弧成功信号扩展DI编号
	  * @return  错误码
	  */
	errno_t SetArcDoneExtDiNum(int DINum);

	 /**
	  * @brief 扩展IO-配置焊机准备信号
	  * @param  [in] DINum  焊机准备信号扩展DI编号
	  * @return  错误码
	  */
	errno_t SetWeldReadyExtDiNum(int DINum);

	 /**
	  * @brief 扩展IO-配置焊接中断恢复信号
	  * @param  [in] reWeldDINum  焊接中断后恢复焊接信号扩展DI编号
	  * @param  [in] abortWeldDINum  焊接中断后退出焊接信号扩展DI编号
	  * @return  错误码
	  */
	 errno_t SetExtDIWeldBreakOffRecover(int reWeldDINum, int abortWeldDINum);

	 /**
	  * @brief 获取扩展DI功能配置
	  * @param [out] DIConfig 扩展DI输入配置；DIConfig[0]-焊机准备扩展DI端口；
											 DIConfig[1]-起弧成功扩展DI端口；
											 DIConfig[2]-焊接中断恢复扩展DI端口；
											 DIConfig[3]-焊接中断退出扩展DI端口；
											 DIConfig[4]-焊丝寻位成功扩展DI端口；
											 DIConfig[5]-激光焊机运行状态扩展DI端口；
											 DIConfig[6]-激光焊机故障状态扩展DI端口；
											 DIConfig[7-15]-预留
	  * @return  错误码
	  */
	 errno_t GetExtDIConfig(int DIConfig[16]);

	 /**
	  * @brief 获取扩展DO功能配置
	  * @param [out] DOConfig 扩展DO输入配置；DOConfig[0]-焊机起弧扩展DO端口；
											 DOConfig[1]-气体检测扩展DO端口；
											 DOConfig[2]-正向送丝扩展DO端口；
											 DOConfig[3]-反向送丝扩展DO端口；
											 DOConfig[4]-焊丝寻位扩展DO端口；
											 DOConfig[5]-焊机控制模式扩展DO端口；
											 DOConfig[6]-激光焊机使能扩展DO端口；
											 DOConfig[7]-激光焊机启动(出光)扩展DO端口；
											 DOConfig[8]-激光焊机复位扩展DO端口；
											 DOConfig[9-15]-预留
	  * @return  错误码
	  */
	 errno_t GetExtDOConfig(int DOConfig[16]);

	 /**
	  * @brief 设置机器人碰撞检测方法
	  * @param [in] method 碰撞检测方法：0-电流模式；1-双编码器；2-电流和双编码器同时开启
	  * @param [in] thresholdMode 碰撞等级阈值方式；0-碰撞等级固定阈值方式；1-自定义碰撞检测阈值
	  * @return  错误码
	  */
	errno_t SetCollisionDetectionMethod(int method, int thresholdMode = 0);

	 /**
	  * @brief 设置静态下碰撞检测开始关闭
	  * @param  [in] status 0-关闭；1-开启
	  * @return  错误码
	  */
	errno_t SetStaticCollisionOnOff(int status);

	 /**
	  * @brief 关节扭矩功率检测
	  * @param  [in] status 0-关闭；1-开启
	  * @param  [in] power 设定最大功率(W);
	  * @return  错误码
	  */
	 errno_t SetPowerLimit(int status, double power);
	
	/**
	* @brief 关节扭矩控制开始
	* @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	* @return  错误码
	*/
	errno_t ServoJTStart(int comType = 0);

	/**
	* @brief 关节扭矩控制
	* @param  [in] torque j1~j6关节扭矩，单位Nm
	* @param  [in] interval 指令周期，单位s，范围[0.001~0.008]
	* @return  错误码
	*/
	errno_t ServoJT(float torque[], double interval);

	/**
	* @brief 关节扭矩控制
	* @param [in] torque j1~j6关节扭矩，单位Nm
	* @param [in] interval 指令周期，单位s，范围[0.001~0.008]
	* @param [in] checkFlag 检测策略 0-不限制；1-限制功率；2-限制速度；3-功率和速度同时限制
	* @param [in] jPowerLimit 关节最大功率限制(W)
	* @param [in] jVelLimit 关节最大速度(°/s)
	* @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	* @return 错误码
	*/
	errno_t ServoJT(float torque[], double interval, int checkFlag, double jPowerLimit[6], double jVelLimit[6], int comType = 0);

	/**
	* @brief 关节扭矩控制结束
	* @param [in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	* @return  错误码
	*/
	errno_t ServoJTEnd(int comType = 0);

	/**
	 * @brief 设置机器人 20004 端口反馈周期
	 * @param [in] period 机器人 20004 端口反馈周期(ms)
	 * @return  错误码
	 */
	errno_t SetRobotRealtimeStateSamplePeriod(int period);

	/**
	 * @brief  获取机器人 20004 端口反馈周期
	 * @param [out] period 机器人 20004 端口反馈周期(ms)
	 * @return  错误码
	 */
	errno_t GetRobotRealtimeStateSamplePeriod(int& period);

	/**
	* @brief 获取机器人关节驱动器温度(℃)
	* @return 错误码
	*/
	errno_t GetJointDriverTemperature(double temperature[]);

	/**
	 * @brief 获取机器人关节驱动器扭矩(Nm)
	 * @return 错误码
	 */
	errno_t GetJointDriverTorque(double torque[]);

	/**
	 * @brief 电弧追踪 + 多层多道补偿开启
	 * @return 错误码
	 */
	errno_t ArcWeldTraceReplayStart();

	/**
	 * @brief 电弧追踪 + 多层多道补偿关闭
	 * @return 错误码
	 */
	errno_t ArcWeldTraceReplayEnd();

	/**
	 * @brief 偏移量坐标变化-多层多道焊
	 * @return 错误码
	 */
	errno_t MultilayerOffsetTrsfToBase(DescTran pointO, DescTran pointX, DescTran pointZ, double dx, double dy, double db, DescPose& offset);

	/**
	* @brief 指定姿态速度开启
	* @param [in] ratio 姿态速度百分比[0-300]
	* @return  错误码
	*/
	errno_t AngularSpeedStart(int ratio);

	/**
	 * @brief 指定姿态速度关闭
	 * @return  错误码
	 */
	errno_t AngularSpeedEnd();

	/**
	 * @brief 机器人软件升级
	 * @param [in] filePath 软件升级包全路径
	 * @param [in] block 是否阻塞至升级完成 true:阻塞；false:非阻塞
	 * @return  错误码
	 */
	errno_t SoftwareUpgrade(std::string filePath, bool block);

	/**
	* @brief  获取机器人软件升级状态
	* @param [out] state 机器人软件包升级状态(0-空闲中或上传升级包中；1~100：升级完成百分比；-1:升级软件失败；-2：校验失败；-3：版本校验失败；-4：解压失败；-5：用户配置升级失败；-6：外设配置升级失败；-7：扩展轴配置升级失败；-8：机器人配置升级失败；-9：DH参数配置升级失败)
	* @return  错误码
	*/
	errno_t GetSoftwareUpgradeState(int &state);

	/**
	 * @brief 设置485扩展轴运动加减速度
	 * @param [in] acc 485扩展轴运动加速度
	 * @param [in] dec 485扩展轴运动减速度
	 * @return  错误码
	 */
	errno_t AuxServoSetAcc(double acc, double dec);

	/**
	 * @brief 设置485扩展轴急停加减速度
	 * @param [in] acc 485扩展轴急停加速度
	 * @param [in] dec 485扩展轴急停减速度
	 * @return  错误码
	 */
	errno_t AuxServoSetEmergencyStopAcc(double acc, double dec);

	/**
	 * @brief 获取485扩展轴运动加减速度
	 * @param [out] acc 485扩展轴运动加速度
	 * @param [out] dec 485扩展轴运动减速度
	 * @return  错误码
	 */
	errno_t AuxServoGetAcc(double& acc, double& dec);

	/**
	 * @brief 获取485扩展轴急停加减速度
	 * @param [out] acc 485扩展轴急停加速度
	 * @param [out] dec 485扩展轴急停减速度
	 * @return  错误码
	 */
	errno_t AuxServoGetEmergencyStopAcc(double& acc, double& dec);

	/**
	 * @brief 获取末端通讯参数
	 * @param param 末端通讯参数
	 * @return  错误码
	 */
	errno_t GetAxleCommunicationParam(AxleComParam* param);

	/**
	 * @brief 设置末端通讯参数
	 * @param param  末端通讯参数
	 * @return  错误码
	 */
	errno_t SetAxleCommunicationParam(AxleComParam param);

	/**
	 * @brief 设置末端文件传输类型
	 * @param type 1-MCU升级文件；2-LUA文件
	 * @return  错误码
	 */
	errno_t SetAxleFileType(int type);

	/**
	 * @brief 设置启用末端LUA执行
	 * @param enable 0-不启用；1-启用
	 * @return  错误码
	 */
	errno_t SetAxleLuaEnable(int enable);

	/**
	 * @brief 末端LUA文件异常错误恢复
	 * @param status 0-不恢复；1-恢复
	 * @return  错误码
	 */
	errno_t SetRecoverAxleLuaErr(int status);

	/**
	 * @brief 获取末端LUA执行使能状态
	 * @param status status[0]: 0-未使能；1-已使能
	 * @return  错误码
	 */
	errno_t GetAxleLuaEnableStatus(int status[]);

	/**
	* @brief 设置末端LUA末端设备启用类型
	* @param [in] forceSensorEnable 力传感器启用状态，0-不启用；1-启用
	* @param [in] gripperEnable 夹爪启用状态，0-不启用；1-启用
	* @param [in] IOEnable IO设备启用状态，0-不启用；1-启用
	* @param [in] dexhandEnable 灵巧手设备启用状态，0-不启用；1-启用
	* @param [in] suckerEnable 末端吸盘设备启用状态，0-不启用；1-启用；
	* 默认-1：不传或传-1时按原四参数下发，兼容未升级控制器
	* @return 错误码
	*/
	errno_t SetAxleLuaEnableDeviceType(int forceSensorEnable, int gripperEnable, int IOEnable, int dexhandEnable, int suckerEnable = -1);

	/**
	 * @brief 获取末端LUA末端设备启用类型
	 * @param [out] forceSensorEnable 力传感器启用状态，0-不启用；1-启用
	 * @param [out] gripperEnable 夹爪启用状态，0-不启用；1-启用
	 * @param [out] IOEnable IO设备启用状态，0-不启用；1-启用
	 * @param [out] dexhandEnable 灵巧手启用状态，0-不启用；1-启用
	 * @return  错误码
	 */
	errno_t GetAxleLuaEnableDeviceType(int* forceSensorEnable, int* gripperEnable, int* IOEnable, int* dexhandEnable);

	/**
	 * @brief 获取当前配置的末端设备
	 * @param [out] forceSensorEnable 力传感器启用设备编号 0-未启用；1-启用
	 * @param [out] gripperEnable 夹爪启用设备编号，0-不启用；1-启用
	 * @param [out] IODeviceEnable IO设备启用设备编号，0-不启用；1-启用
	 * @param [out] decHandEnable 灵巧手启用设备编号，0-不启用；1-启用
	 * @return  错误码
	 */
	errno_t GetAxleLuaEnableDevice(int forceSensorEnable[], int gripperEnable[], int IODeviceEnable[], int decHandEnable[]);

	/**
	 * @brief 设置启用夹爪动作控制功能
	 * @param id 夹爪设备编号
	 * @param func func[0]-夹爪使能；func[1]-夹爪初始化；func[2]-位置设置；func[3]-速度设置；func[4]-力矩设置；func[6]-读夹爪状态；
         func[7]-读初始化状态；func[8]-读故障码；func[9]-读位置；func[10]-读速度；func[11]-读力矩; func[12]-旋转夹爪旋转圈数设置； 
         func[13]-旋转夹爪旋转速度设置； func[14]-旋转夹爪旋转力矩设置； func[15]-读旋转夹爪状态；func[16]-读旋转夹爪初始化状态；
         func[17]-读旋转夹爪圈数；func[18]-读旋转夹爪速度；func[19]-读旋转夹爪力矩；func[20]-多轴同步运动设置；func[21]-故障清除指令；
         func[22]-单轴运行状态；func[23]-所有轴运行状态；
	 * @return  错误码
	 */
	errno_t SetAxleLuaGripperFunc(int id, int func[32]);

	/**
	 * @brief 获取启用夹爪动作控制功能
	 * @param id 夹爪设备编号
	 * @param func func[0]-夹爪使能；func[1]-夹爪初始化；func[2]-位置设置；func[3]-速度设置；func[4]-力矩设置；func[6]-读夹爪状态；
         func[7]-读初始化状态；func[8]-读故障码；func[9]-读位置；func[10]-读速度；func[11]-读力矩; func[12]-旋转夹爪旋转圈数设置； 
         func[13]-旋转夹爪旋转速度设置； func[14]-旋转夹爪旋转力矩设置； func[15]-读旋转夹爪状态；func[16]-读旋转夹爪初始化状态；
         func[17]-读旋转夹爪圈数；func[18]-读旋转夹爪速度；func[19]-读旋转夹爪力矩；func[20]-多轴同步运动设置；func[21]-故障清除指令；
         func[22]-单轴运行状态；func[23]-所有轴运行状态；
	 * @return  错误码
	 */
	errno_t GetAxleLuaGripperFunc(int id, int func[32]);

	/**
	 * @brief 设置控制器外设协议LUA文件名
	 * @param id 协议编号
	 * @param name lua文件名称 “CTRL_LUA_test.lua”
	 * @return  错误码
	 */
	errno_t SetCtrlOpenLUAName(int id, std::string name);

	/**
	 * @brief 获取当前配置的控制器外设协议LUA文件名
	 * @param name 4个lua文件名称 “CTRL_LUA_test.lua”
	 * @return  错误码
	 */
	errno_t GetCtrlOpenLUAName(std::string name[]);

	/**
	 * @brief 加载控制器LUA协议
	 * @param id 控制器LUA协议编号
	 * @return  错误码
	 */
	errno_t LoadCtrlOpenLUA(int id);

	/**
	 * @brief 卸载控制器LUA协议
	 * @param id 控制器LUA协议编号
	 * @return  错误码
	 */
	errno_t UnloadCtrlOpenLUA(int id);

	/**
	 * @brief 设置控制器LUA协议错误码
	 * @param id 控制器LUA协议编号
	 * @return  错误码
	 */
	errno_t SetCtrlOpenLuaErrCode(int id, int code);

	/**
	 * @brief 机器人Ethercat从站文件写入
	 * @param type 从站文件类型，1-升级从站文件；2-升级从站配置文件
	 * @param slaveID 从站号
	 * @param fileName 上传文件名
	 * @return  错误码
	 */
	errno_t SlaveFileWrite(int type, int slaveID, std::string fileName);

	/**
	 * @brief 上传末端Lua开放协议文件
	 * @param filePath 本地lua文件路径名 ".../AXLE_LUA_End_DaHuan.lua"
	 * @return 错误码
	 */
	errno_t AxleLuaUpload(std::string filePath);

	/**
	 * @brief 机器人Ethercat从站进入boot模式
	 * @return  错误码
	 */
	errno_t SetSysServoBootMode();

	/**
	 * @brief 可移动装置使能
	 * @param enable false-去使能；true-使能
	 * @return 错误码
	 */
	errno_t TractorEnable(bool enable);

	/**
	 * @brief 可移动装置回零
	 * @return 错误码
	 */
	errno_t TractorHoming();

	/**
	 * @brief 可移动装置直线运动
	 * @param distance 直线运动距离（mm）
	 * @param vel 直线运动速度百分比（0-100）
	 * @return 错误码
	 */
	errno_t TractorMoveL(double distance, double vel);

	/**
	 * @brief 可移动装置圆弧运动
	 * @param radio 圆弧运动半径（mm）
	 * @param angle 圆弧运动角度（°）
	 * @param vel 直线运动速度百分比（0-100）
	 * @return 错误码
	 */
	errno_t TractorMoveC(double radio, double angle, double vel);

	/**
	 * @brief 可移动装置停止运动
	 * @return 错误码
	 */
	errno_t TractorStop();

	/**
	 * @brief 设置焊丝寻位扩展IO端口
	 * @param searchDoneDINum 焊丝寻位成功DO端口(0-127)
	 * @param searchStartDONum 焊丝寻位启停控制DO端口(0-127)
	 * @return 错误码
	 */
	errno_t SetWireSearchExtDIONum(int searchDoneDINum, int searchStartDONum);

	/**
	 * @brief 设置焊机控制模式扩展DO端口
	 * @param DONum 焊机控制模式DO端口(0-127)
	 * @return 错误码
	 */
	errno_t SetWeldMachineCtrlModeExtDoNum(int DONum);

	/**
	* @brief 设置焊机控制模式
	* @param [in] mode 焊机控制模式;0-直流一元模式；1-脉冲一元模式；2-JOB模式；3-近控模式；4-分别模式；5-CC/CV模式；6-TIG；7-CMT,8-松下-有脉冲模式，9-松下-无脉冲模式
	* @param [in] ioType 控制类型；0-控制箱IO;1-数字通信协议(UDP);2-数字通信协议(ModbusTCP)
	* @return 错误码
	*/
	errno_t SetWeldMachineCtrlMode(int mode, int ioType = 1);

	/**
	* @brief 获取焊机控制模式
	* @param [out] mode 焊机控制模式;0-直流一元模式；1-脉冲一元模式；2-JOB模式；3-近控模式；4-分别模式；5-CC/CV模式；6-TIG；7-CMT
	* @return 错误码
	*/
	errno_t GetWeldMachineCtrlMode(int& mode);

	/**
	* @brief 开始奇异位姿保护
	* @param [in] protectMode 奇异保护模式，0：关节模式；1-笛卡尔模式
	* @param [in] minShoulderPos 肩奇异调整范围(mm), 默认100
	* @param [in] minElbowPos 肘奇异调整范围(mm), 默认50
	* @param [in] minWristPos 腕奇异调整范围(°), 默认10
	* @return 错误码
	*/
	errno_t SingularAvoidStart(int protectMode, double minShoulderPos, double minElbowPos, double minWristPos);

	/**
	* @brief 停止奇异位姿保护
	* @return 错误码
	*/
	errno_t SingularAvoidEnd();

	/**
	* @brief 开始Ptp运动FIR滤波
	* @param [in] maxAcc 最大加速度极值(deg/s2)
	* @param [in] maxJek 统一关节急动度极值(deg/s3)
	* @return 错误码
	*/
	errno_t PtpFIRPlanningStart(double maxAcc, double maxJek = 1000);

	/**
	* @brief 关闭Ptp运动FIR滤波
	* @return 错误码
	*/
	errno_t PtpFIRPlanningEnd();

	/**
	* @brief 开始LIN、ARC运动FIR滤波
	* @param [in] maxAccLin 线加速度极值(mm/s2)
	* @param [in] maxAccDeg 角加速度极值(deg/s2)
	* @param [in] maxJerkLin 线加加速度极值(mm/s3)
	* @param [in] maxJerkDeg 角加加速度极值(deg/s3)
	* @return 错误码
	*/
	errno_t LinArcFIRPlanningStart(double maxAccLin, double maxAccDeg, double maxJerkLin, double maxJerkDeg);

	/**
	* @brief 关闭LIN、ARC运动FIR滤波
	* @return 错误码
	*/
	errno_t LinArcFIRPlanningEnd();

	/**
	 * @brief 上传轨迹J文件
	 * @param [in] filePath 上传轨迹文件的全路径名   C://test/testJ.txt
	 * @return 错误码
	 */
	errno_t TrajectoryJUpLoad(const std::string& filePath);

	/**
	 * @brief 删除轨迹J文件
	 * @param [in] fileName 文件名称 testJ.txt
	 * @return 错误码
	 */
	errno_t TrajectoryJDelete(const std::string& fileName);

	/**
	 * @brief 根据点位信息计算工具坐标系
	 * @param [in] method 计算方法；0-四点法；1-六点法
	 * @param [in] pos 关节位置组，四点法时数组长度为4个，六点法时数组长度为6个
	 * @param [out] coord 工具坐标系结果
	 * @return 错误码
	 */
	errno_t ComputeToolCoordWithPoints(int method, JointPos pos[], DescPose& coord);

	/**
	 * @brief 根据点位信息计算工件坐标系
	 * @param [in] method 计算方法；0：原点-x轴-z轴  1：原点-x轴-xy平面
	 * @param [in] pos 三个TCP位置组
	 * @param [in] refFrame 参考坐标系
	 * @param [out] coord 工具坐标系结果
	 * @return 错误码
	 */
	errno_t ComputeWObjCoordWithPoints(int method, DescPose pos[], int refFrame, DescPose& coord);

	/**
	 * @brief 设置机器人焊接电弧意外中断检测参数
	 * @param [in] checkEnable 是否使能检测；0-不使能；1-使能
	 * @param [in] arcInterruptTimeLength 电弧中断确认时长(ms)
	 * @return 错误码
	 */
	errno_t WeldingSetCheckArcInterruptionParam(int checkEnable, int arcInterruptTimeLength);

	/**
	 * @brief 获取机器人焊接电弧意外中断检测参数
	 * @param [out] checkEnable 是否使能检测；0-不使能；1-使能
	 * @param [out] arcInterruptTimeLength 电弧中断确认时长(ms)
	 * @return 错误码
	 */
	errno_t WeldingGetCheckArcInterruptionParam(int* checkEnable, int* arcInterruptTimeLength);

	/**
	 * @brief 设置机器人焊接中断恢复参数
	 * @param [in] enable 是否使能焊接中断恢复
	 * @param [in] length 焊缝重叠距离(mm)
	 * @param [in] velocity 机器人回到再起弧点速度百分比(0-100)
	 * @param [in] moveType 机器人运动到再起弧点方式；0-LIN；1-PTP
	 * @return 错误码
	 */
	errno_t WeldingSetReWeldAfterBreakOffParam(int enable, double length, double velocity, int moveType);

	/**
	 * @brief 获取机器人焊接中断恢复参数
	 * @param [out] enable 是否使能焊接中断恢复
	 * @param [out] length 焊缝重叠距离(mm)
	 * @param [out] velocity 机器人回到再起弧点速度百分比(0-100)
	 * @param [out] moveType 机器人运动到再起弧点方式；0-LIN；1-PTP
	 * @return 错误码
	 */
	errno_t WeldingGetReWeldAfterBreakOffParam(int* enable, double* length, double* velocity, int* moveType);

	/**
	 * @brief 设置机器人焊接中断后恢复焊接
	 * @return 错误码
	 */
	errno_t WeldingStartReWeldAfterBreakOff();

	/**
	 * @brief 设置机器人焊接中断后退出焊接
	 * @return 错误码
	 */
	errno_t WeldingAbortWeldAfterBreakOff();

	/**
	 * @brief 激光轨迹记录
	 * @param [in] status 0-停止记录；1-实时跟踪；2-开始记录；3-轨迹复现；4-边记录边复现
	 * @param [in] delayMode 数据处理方式。0-延时时间；1-延时距离
	 * @param [in] delayTime 激光传感器起始点运动到机器人焊枪处所需要的时间(ms)
	 * @param [in] delayDisExAxisNum 延时距离对应外部轴号，bit0-3对应轴1-4
	 * @param [in] delayDis 激光传感器起始点运动到机器人焊枪处所需要的距离(mm/°)
	 * @param [in] sensitivePara 补偿灵敏度系数(0~1)
	 * @param [in] trackMode 定点跟踪类型。0-扩展轴异步运动；1-机器人
	 * @param [in] triggerMode 定点跟踪触发方式。0-跟踪时长；1-IO
	 * @param [in] runTime 机器人定点跟踪时长(s)
	 * @param [in] speed 机器人运动速度百分比
	 * @return 错误码
	 */
	errno_t LaserSensorRecord(int status, int delayMode, int delayTime, int delayDisExAxisNum, double delayDis, double sensitivePara, int trackMode, int triggerMode, int runTime, double speed);

	errno_t LaserTrackingLaserOn(int weldId);

	errno_t LaserTrackingLaserOff();

	errno_t LaserTrackingTrackOn(int coordId);

	errno_t LaserTrackingTrackOff();

	errno_t LaserTrackingSearchStart(int direction, DescTran directionPoint, int vel, int distance, int timeout, int posSensorNum);


	/**
	 * @brief 激光外设打开关闭函数
	 * @param [in] OnOff 0-关闭 1-打开
	 * @param [in] weldId 焊缝ID 默认为0
	 * @return 错误码
	 */
	errno_t LaserTrackingLaserOnOff(int OnOff,int weldId);

	/**
	 * @brief 激光跟踪开始结束函数
	 * @param [in] OnOff 0-结束 1-开始
	 * @param [in] coordId 激光外设工具坐标系编号
	 * @return 错误码
	 */
	errno_t LaserTrackingTrackOnOff(int OnOff, int coordId);

	/**
	 * @brief 激光寻位-固定方向
	 * @param [in] direction 0-x+ 1-x- 2-y+ 3-y- 4-z+ 5-z-
	 * @param [in] vel 速度 单位%
	 * @param [in] distance 最大寻位距离 单位mm
	 * @param [in] distance 寻位超时时间 单位ms
	 * @param [in] posSensorNum 激光标定的工具坐标编号
	 * @return 错误码
	 */
	errno_t LaserTrackingSearchStart_xyz(int direction, int vel, int distance, int timeout, int posSensorNum);

	/**
	 * @brief 激光寻位-任意方向
	 * @param [in] directionPoint 寻位输入的点的xyz左边
	 * @param [in] vel 速度 单位%
	 * @param [in] distance 最大寻位距离 单位mm
	 * @param [in] distance 寻位超时时间 单位ms
	 * @param [in] posSensorNum 激光标定的工具坐标编号
	 * @return 错误码
	 */
	errno_t LaserTrackingSearchStart_point(DescTran directionPoint, int vel, int distance, int timeout, int posSensorNum);

	/**
	 * @brief 激光寻位结束
	 * @return 错误码
	 */
	errno_t LaserTrackingSearchStop();

	/**
	 * @brief 激光网络参数配置
	 * @param [in] ip 激光外设的ip地址
	 * @param [in] port 激光外设的端口号
	 * @return 错误码
	 */
	errno_t LaserTrackingSensorConfig(std::string ip, int port);

	/**
	 * @brief 激光外设采样周期配置
	 * @param [in] period 激光外设采样周期 单位ms
	 * @return 错误码
	 */
	errno_t LaserTrackingSensorSamplePeriod(int period);

	/**
	 * @brief 激光外设驱动加载
	 * @param [in] type 激光外设驱动的协议类型 101-睿牛 102-创想 103-全视 104-同舟 105-奥太
	 * @return 错误码
	 */
	errno_t LoadPosSensorDriver(int type);

	/**
	 * @brief 激光外设驱动卸载
	 * @return 错误码
	 */
	errno_t UnLoadPosSensorDriver();

	/**
	 * @brief 激光焊缝轨迹记录
	 * @param [in] status 0-停止记录 1-实时跟踪  2-开始记录
	 * @param [in] delayTime 延时时间 单位ms
	 * @return 错误码
	 */
	errno_t LaserSensorRecord1(int status, int delayTime);

	/**
	 * @brief 激光焊缝轨迹复现
	 * @param [in] delayTime 延时时间 单位ms
	 * @param [in] speed 速度 单位%
	 * @return 错误码
	 */
	errno_t LaserSensorReplay(int delayTime, double speed);


	/**
	 * @brief 激光跟踪复现
	 * @return 错误码
	 */
	errno_t MoveLTR();

	/**
	 * @brief 激光焊缝轨迹复现
	 * @param [in] delayMode 模式 0-延时时间 1-延时距离
	 * @param [in] delayTime 延时时间 单位ms
	 * @param [in] delayDisExAxisNum 扩展轴编号
	 * @param [in] delayDis 延时距离 单位mm
	 * @param [in] sensitivePara 补偿灵敏系数
	 * @param [in] trackMode 定点跟踪类型。0-扩展轴异步运动；1-机器人
	 * @param [in] triggerMode 定点跟踪触发方式。0-跟踪时长；1-IO
	 * @param [in] runTime 机器人定点跟踪时长(s)
	 * @param [in] speed 速度 单位%
	 * @return 错误码
	 */
	errno_t LaserSensorRecordandReplay(int delayMode, int delayTime, int delayDisExAxisNum, double delayDis, double sensitivePara, int trackMode, int triggerMode, double runTime, double speed);

	/**
	 * @brief 运动到焊缝记录的起点
	 * @param [in] moveType 0-moveJ 1-moveL
	 * @param [in] ovl 速度 单位%
	 * @return 错误码
	 */
	errno_t MoveToLaserRecordStart(int moveType, double ovl);

	/**
	 * @brief 运动到焊缝记录的终点
	 * @param [in] moveType 0-moveJ 1-moveL
	 * @param [in] ovl 速度 单位%
	 * @return 错误码
	 */
	errno_t MoveToLaserRecordEnd(int moveType, double ovl);


	/**
	 * @brief 运动到激光传感器寻位点
	 * @param [in] moveFlag 运动类型：0-PTP；1-LIN
	 * @param [in] ovl 速度缩放因子，0-100
	 * @param [in] dataFlag 焊缝缓存数据选择：0-执行规划数据；1-执行记录数据
	 * @param [in] plateType 板材类型：0-波纹板；1-瓦楞板；2-围栏板；3-油桶；4-波纹甲壳钢
	 * @param [in] trackOffectType 激光传感器偏移类型：0-不偏移；1-基坐标系偏移；2-工具坐标系偏移；3-激光传感器原始数据偏移
	 * @param [in] offset 偏移量
	 * @return 错误码
	 */
	errno_t MoveToLaserSeamPos(int moveFlag, double ovl, int dataFlag, int plateType, int trackOffectType, DescPose offset);

	/**
	 * @brief 获取激光传感器寻位点坐标信息
	 * @param [in] trackOffectType 激光传感器偏移类型：0-不偏移；1-基坐标系偏移；2-工具坐标系偏移；3-激光传感器原始数据偏移
	 * @param [in] offset 偏移量
	 * @param [out] jPos 关节位置[°]
	 * @param [out] descPos 笛卡尔位置[mm]
	 * @param [out] tool 工具坐标系
	 * @param [out] user 工件坐标系
	 * @param [out] exaxis 扩展轴位置[mm]
	 * @return 错误码
	 */
	errno_t GetLaserSeamPos(int trackOffectType, DescPose offset, JointPos& jPos, DescPose& descPos, int& tool, int& user, ExaxisPos& exaxis);

	/**
	 * @brief 摆动渐变开始
	 * @param [in] weaveChangeFlag 1-变摆动参数；2-变摆动参数+焊接速度
	 * @param [in] weaveNum 摆动编号 
	 * @param [in] velStart 焊接开始速度，(cm/min)
	 * @param [in] velEnd 焊接结束速度，(cm/min)
	 * @return 错误码
	 */
	errno_t WeaveChangeStart(int weaveChangeFlag, int weaveNum, double velStart, double velEnd);

	/**
	 * @brief 摆动渐变结束
	 * @return 错误码
	 */
	errno_t WeaveChangeEnd();

	/**
	 * @brief 轨迹预处理(轨迹前瞻)
	 * @param [in] name  轨迹文件名
	 * @param [in] mode 采样模式，0-不进行采样；1-等数据间隔采样；2-等误差限制采样
	 * @param [in] errorLim 误差限制，使用直线拟合生效
	 * @param [in] type 平滑方式，0-贝塞尔平滑
	 * @param [in] precision 平滑精度，使用贝塞尔平滑时生效
	 * @param [in] vamx 设定的最大速度，mm/s
	 * @param [in] amax 设定的最大加速度，mm/s2
	 * @param [in] jmax 设定的最大加加速度，mm/s3
	 * @param [in] flag 匀速前瞻开启开关 0-不开启；1-开启
	 * @return 错误码
	 */
	errno_t LoadTrajectoryLA(char name[30], int mode, double errorLim, int type, double precision, double vamx, double amax, double jmax, int flag = 0);

	/**
	 * @brief 轨迹复现(轨迹前瞻)
	 * @return 错误码
	 */
	errno_t MoveTrajectoryLA();

	/**
	 * @brief 自定义碰撞检测阈值功能开始，设置关节端和TCP端的碰撞检测阈值
	 * @param [in] flag 1-仅关节检测开启；2-仅TCP检测开启；3-关节和TCP检测同时开启
	 * @param [in] jointDetectionThreshould 关节碰撞检测阈值 j1-j6
	 * @param [in] tcpDetectionThreshould TCP碰撞检测阈值，xyzabc
	 * @param [in] block 0-非阻塞；1-阻塞
	 * @return 错误码
	 */
	errno_t CustomCollisionDetectionStart(int flag, double jointDetectionThreshould[6], double tcpDetectionThreshould[6], int block);

	/**
	 * @brief 自定义碰撞检测阈值功能关闭
	 * @return 错误码
	 */
	errno_t CustomCollisionDetectionEnd();

	/**
	 * @brief 加速度平滑开启
	 * @param [in] saveFlag 是否断电保存
	 * @return 错误码
	 */
	errno_t AccSmoothStart(bool saveFlag);

	/**
	 * @brief 加速度平滑关闭
	 * @param [in] saveFlag 是否断电保存
	 * @return 错误码
	 */
	errno_t AccSmoothEnd(bool saveFlag);

	/**
	 * @brief 控制器日志下载
	 * @param [in] savePath 保存文件路径"D://zDown/"
	 * @return 错误码
	 */
	errno_t RbLogDownload(std::string savePath);

	/**
	 * @brief 所有数据源下载
	 * @param [in] savePath 保存文件路径"D://zDown/"
	 * @return 错误码
	 */
	errno_t AllDataSourceDownload(std::string savePath);

	/**
	 * @brief 数据备份包下载
	 * @param [in] savePath 保存文件路径"D://zDown/"
	 * @return 错误码
	 */
	errno_t DataPackageDownload(std::string savePath);

	/**
	 * @brief 获取控制箱SN码
	 * @param [out] SNCode 控制箱SN码
	 * @return 错误码
	 */
	errno_t GetRobotSN(std::string& SNCode);

	/**
	 * @brief 关闭机器人操作系统
	 * @return 错误码
	 */
	errno_t ShutDownRobotOS();

	/**
	 * @brief 传送带通讯输入检测
	 * @param [in] timeout 等待超时时间ms
	 * @return 错误码
	 */
	errno_t ConveyorComDetect(int timeout);

	/**
	 * @brief 传送带通讯输入检测触发
	 * @return 错误码
	 */
	errno_t ConveyorComDetectTrigger();

	/**
	 * @brief 电弧跟踪焊机电流反馈AI通道选择
	 * @param [in]  channel 通道；0-扩展AI0；1-扩展AI1；2-扩展AI2；3-扩展AI3；4-控制箱AI0；5-控制箱AI1
	 * @return 错误码
	 */
	errno_t ArcWeldTraceAIChannelCurrent(int channel);

	/**
	 * @brief 电弧跟踪焊机电压反馈AI通道选择
	 * @param [in]  channel 通道；0-扩展AI0；1-扩展AI1；2-扩展AI2；3-扩展AI3；4-控制箱AI0；5-控制箱AI1
	 * @return 错误码
	 */
	errno_t ArcWeldTraceAIChannelVoltage(int channel);

	/**
	 * @brief 电弧跟踪焊机电流反馈转换参数
	 * @param [in] AILow AI通道下限，默认值0V，范围[0-10V]
	 * @param [in] AIHigh AI通道上限，默认值10V，范围[0-10V]
	 * @param [in] currentLow AI通道下限对应焊机电流值，默认值0V，范围[0-200V]
	 * @param [in] currentHigh AI通道上限对应焊机电流值，默认值100V，范围[0-200V]
	 * @return 错误码
	 */
	errno_t ArcWeldTraceCurrentPara(float AILow, float AIHigh, float currentLow, float currentHigh);

	/**
	 * @brief 电弧跟踪焊机电压反馈转换参数
	 * @param [in] AILow AI通道下限，默认值0V，范围[0-10V]
	 * @param [in] AIHigh AI通道上限，默认值10V，范围[0-10V]
	 * @param [in] voltageLow AI通道下限对应焊机电压值，默认值0V，范围[0-200V]
	 * @param [in] voltageHigh AI通道上限对应焊机电压值，默认值100V，范围[0-200V]
	 * @return 错误码
	 */
	errno_t ArcWeldTraceVoltagePara(float AILow, float AIHigh, float voltageLow, float voltageHigh);

	/**
	 * @brief 设置焊接电压渐变开始
	 * @param [in] IOType 控制类型；0-控制箱IO；1-数字通信协议(UDP);2-数字通信协议(ModbusTCP)
	 * @param [in] voltageStart 起始焊接电压(V)
	 * @param [in] voltageEnd 终止焊接电压(V)
	 * @param [in] AOIndex 控制箱AO端口号(0-1)
	 * @param [in] blend 是否平滑 0-不平滑；1-平滑
	 * @return 错误码
	 */
	errno_t WeldingSetVoltageGradualChangeStart(int IOType, double voltageStart, double voltageEnd, int AOIndex, int blend);

	/**
	 * @brief 设置焊接电压渐变结束
	 * @return 错误码
	 */
	errno_t WeldingSetVoltageGradualChangeEnd();

	/**
	 * @brief 设置焊接电流渐变开始
	 * @param [in] IOType 控制类型；0-控制箱IO；1-数字通信协议(UDP);2-数字通信协议(ModbusTCP)
	 * @param [in] voltageStart 起始焊接电流(A)
	 * @param [in] voltageEnd 终止焊接电流(A)
	 * @param [in] AOIndex 控制箱AO端口号(0-1)
	 * @param [in] blend 是否平滑 0-不平滑；1-平滑
	 * @return 错误码
	 */
	errno_t WeldingSetCurrentGradualChangeStart(int IOType, double currentStart, double currentEnd, int AOIndex, int blend);

	/**
	 * @brief 设置焊接电流渐变结束
	 * @return 错误码
	 */
	errno_t WeldingSetCurrentGradualChangeEnd();

	/**
	 * @brief 获取SmartTool按钮状态
	 * @param [out] state SmartTool手柄按钮状态;(bit0:0-通信正常；1-通信掉线；bit1-撤销操作；bit2-清空程序；
	bit3-A键；bit4-B键；bit5-C键；bit6-D键；bit7-E键；bit8-IO键；bit9-手自动；bit10开始)
	 * @return 错误码
	 */
	errno_t GetSmarttoolBtnState(int& state);

	/**
	 * @brief 获取扩展轴坐标系
	 * @param [out] coord 扩展轴坐标系
	 * @return 错误码
	 */
	errno_t ExtAxisGetCoord(DescPose& coord);

	/**
	 * @brief 设置宽电压控制箱温度及风扇电流监控参数
	 * @param [in] enable 0-不使能监测；1-使能监测
	 * @param [in] period 监测周期(s),范围1-100
	 * @return 错误码
	 */
	errno_t SetWideBoxTempFanMonitorParam(int enable, int period);

	/**
	 * @brief 获取宽电压控制箱温度及风扇电流监控参数
	 * @param [out] enable 0-不使能监测；1-使能监测
	 * @param [out] period 监测周期(s),范围1-100
	 * @return 错误码
	 */
	errno_t GetWideBoxTempFanMonitorParam(int &enable, int &period);

	/**
	 * @brief 设置焦点标定点
	 * @param [in] pointNum 焦点标定点编号 1-8
	 * @param [in] point 标定点坐标
	 * @return 错误码
	 */
	errno_t SetFocusCalibPoint(int pointNum, DescPose point);

	/**
	 * @brief 计算焦点标定结果
	 * @param [in] pointNum 标定点个数
	 * @param [out] resultPos 标定结果XYZ
	 * @param [out] accuracy 标定精度误差
	 * @return 错误码
	 */
	errno_t ComputeFocusCalib(int pointNum, DescTran& resultPos, float& accuracy);

	/**
	 * @brief 开启焦点跟随
	 * @param [in] kp 比例参数，默认50.0
	 * @param [in] kpredict 前馈参数，默认19.0
	 * @param [in] aMax 最大角加速度限制，默认1440°/s^2
	 * @param [in] vMax 最大角速度限制，默认180°/s
	 * @param [in] type 锁定X轴指向(0-参考输入矢量；1-水平；2-垂直)
	 * @return 错误码
	 */
	errno_t FocusStart(double kp, double kpredict, double aMax, double vMax, int type);

	/**
	 * @brief 停止焦点跟随
	 * @return 错误码
	 */
	errno_t FocusEnd();

	/**
	 * @brief 设置焦点坐标
	 * @param [in] pos 焦点坐标XYZ
	 * @return 错误码
	 */
	errno_t SetFocusPosition(DescTran pos);

	/**
	 * @brief 设置编码器升级(暂未开放)
	 * @param [in] path 本地升级包全路径(D://zUP/XXXXX.bin)
	 * @return 错误码
	 */
	errno_t SetEncoderUpgrade(std::string path);

	/**
	 * @brief 设置关节固件升级
	 * @param [in] type 升级文件类型；1-升级固件(使用前需要使机器人进入boot模式)；2-升级从站配置文件(使用前需要去使能机器人)
	 * @param [in] path 本地升级包全路径(D://zUP/XXXXX.bin)
	 * @return 错误码
	 */
	errno_t SetJointFirmwareUpgrade(int type, std::string path);

	/**
	 * @brief 设置控制箱固件升级
	 * @param [in] type 升级文件类型；1-升级固件(使用前需要使机器人进入boot模式)；2-升级从站配置文件(使用前需要去使能机器人)
	 * @param [in] path 本地升级包全路径(D://zUP/XXXXX.bin)
	 * @return 错误码
	 */
	errno_t SetCtrlFirmwareUpgrade(int type, std::string path);

	/**
	 * @brief 设置末端固件升级
	 * @param [in] type 升级文件类型；1-升级固件(使用前需要使机器人进入boot模式)；2-升级从站配置文件(使用前需要去使能机器人)
	 * @param [in] path 本地升级包全路径(D://zUP/XXXXX.bin)
	 * @return 错误码
	 */
	errno_t SetEndFirmwareUpgrade(int type, std::string path);

	/**
	 * @brief 关节全参数配置文件升级(使用前需要去使能机器人)
	 * @param [in] path 本地升级包全路径(D://zUP/XXXXX.bin)
	 * @return 错误码
	 */
	errno_t JointAllParamUpgrade(std::string path);

	/**
	 * @brief 设置机器人型号(使用前需要去使能机器人)
	 * @param [in] type 机器人型号
	 * @return 错误码
	 */
	errno_t SetRobotType(int type);

	/**
	 * @brief 激光传感器记录点
	 * @param [in] coordID 激光传感器坐标系
	 * @param [out] desc 激光传感器识别点笛卡尔位置
	 * @param [out] joint 激光传感器识别点关节位置
	 * @param [out] exaxis 激光传感器识别点扩展轴位置
	 * @return 错误码
	 */
	errno_t LaserRecordPoint(int coordID, DescPose& desc, JointPos& joint, ExaxisPos& exaxis);

	/**
	 * @brief 设置扩展轴与机器人同步运动策略
	 * @param [in] strategy 策略；0-以机器人为主；1-扩展轴与机器人同步
	 * @return 错误码
	 */
	errno_t SetExAxisRobotPlan(int strategy);

	/**
	* @brief  设置与机器人通讯重连参数
	* @param  [in] enable  网络故障时使能重连 true-使能 false-不使能
	* @param  [in] reconnectTime 重连时间，单位ms
	* @param  [in] period 重连周期，单位ms
	* @return  错误码
	*/
	errno_t SetReConnectParam(bool enable, int reconnectTime = 30000, int period = 50);

	/**
	 * @brief  获取从站板卡参数
	 * @param  [out] type  0-Ethercat，1-CClink, 3-Ethercat, 4-EIP
	 * @param  [out] version  协议版本
	 * @param  [out] connState  0-未连接 1-已连接
	 * @return  错误码
	 */
	errno_t GetFieldBusConfig(uint8_t* type, uint8_t* version, uint8_t* connState);
	
	/**
	 * @brief  写入从站DO
	 * @param  [in] DOIndex  DO编号
	 * @param  [in] wirteNum  写入的数量
	 * @param  [in] status[8] 写入的数值，最多写8个
	 * @return  错误码
	 */
	errno_t FieldBusSlaveWriteDO(uint8_t DOIndex, uint8_t wirteNum, uint8_t status[8]);

	/**
	 * @brief  写入从站AO
	 * @param  [in] AOIndex  AO编号
	 * @param  [in] wirteNum  写入的数量
	 * @param  [in] status[8] 写入的数值，最多写8个
	 * @return  错误码
	 */
	errno_t FieldBusSlaveWriteAO(uint8_t AOIndex, uint8_t wirteNum, double status[8]);

	/**
	 * @brief  读取从站DI
	 * @param  [in] DOIndex  DI编号
	 * @param  [in] readeNum  读取的数量
	 * @param  [out] status[8] 读取到的数值，最多读8个
	 * @return  错误码
	 */
	errno_t FieldBusSlaveReadDI(uint8_t DOIndex, uint8_t readNum, uint8_t status[8]);

	/**
	 * @brief  读取从站AI
	 * @param  [in] AOIndex  AI编号
	 * @param  [in] readeNum  读取的数量
	 * @param  [out] status[8] 读取到的数值，最多读8个
	 * @return  错误码
	 */
	errno_t FieldBusSlaveReadAI(uint8_t AIIndex, uint8_t readNum, double status[8]);

	/**
	 * @brief 等待扩展DI输入
	 * @param [in] DIIndex DI编号
	 * @param [in] status 0-低电平；1-高电平
	 * @param [in] waitMs 最大等待时间(ms)
	 * @return 错误码
	 */
	errno_t FieldBusSlaveWaitDI(uint8_t DIIndex, bool status, int waitMs);

	/**
	 * @brief 等待扩展AI输入
	 * @param [in] AIIndex AI编号
	 * @param [in] waitType 0-大于；1-小于
	 * @param [in] value AI值
	 * @param [in] waitMs 最大等待时间(ms)
	 * @return 错误码
	 */
	errno_t FieldBusSlaveWaitAI(uint8_t AIIndex, uint8_t waitType, double value, int waitMs);

	/**
	 * @brief 控制阵列式吸盘
	 * @param [in] slaveID 从站号
	 * @param [in] len 长度
	 * @param [in] ctrlValue 控制值
	 * @return 错误码
	 */
	errno_t SetSuckerCtrl(uint8_t slaveID, uint8_t len, uint8_t ctrlValue[20]);

	/**
	 * @brief 获取阵列式吸盘状态
	 * @param [in] slaveID 从站号
	 * @param [out] state 吸附状态 0-释放物体 1-检测到工件吸附成功 2-没有吸附到物体 3-物体脱离
	 * @param [out] pressValue 当前真空度 单位kpa 
	 * @param [out] error 吸盘当前的错误码
	 * @return 错误码
	 */
	errno_t GetSuckerState(uint8_t slaveID, uint8_t* state, int* pressValue, int* error);

	/**
	 * @brief 等待吸盘状态
	 * @param [in] slaveID 从站号
	 * @param [in] state 吸附状态 0-释放物体 1-检测到工件吸附成功 2-没有吸附到物体 3-物体脱离
	 * @param [in] ms 等待最大时间
	 * @return 错误码
	 */
	errno_t WaitSuckerState(uint8_t slaveID, uint8_t state, int ms);

	/**
	 * @brief 上传Lua文件
	 * @param [in] filePath 本地lua文件路径名
	 * @return 错误码
	 */
	errno_t OpenLuaUpload(std::string filePath);

	/**
	 * @brief 下载开放协议Lua文件
	 * @param [in] fileName 开放协议文件名称“CtrlDev_XXX.lua”
	 * @param [in] savePath 开放协议保存文件路径
	 * @return 错误码
	 */
	errno_t OpenLuaDownload(std::string fileName, std::string savePath);

	/**
	 * @brief 删除开放协议Lua文件
	 * @param [in] fileName 要删除的开放协议lua文件名“CtrlDev_XXX.lua”
	 * @return 错误码
	 */
	errno_t OpenLuaDelete(std::string fileName);

	/**
	 * @brief 删除所有开放协议Lua文件
	 * @return 错误码
	 */
	errno_t AllOpenLuaDelete();

	/**
	* @brief 阻抗启停控制
	* @param [in] status 0：关闭；1-开启
	* @param [in] workSpace 0-关节空间；1-迪卡尔空间
	* @param [in] forceThreshold 触发力阈值(N)
	* @param [in] m 质量参数
	* @param [in] b 阻尼参数
	* @param [in] k 刚度参数
	* @param [in] maxV 最大线速度(mm/s)
	* @param [in] maxVA 最大线加速度(mm/s2)
	* @param [in] maxW 最大角速度(°/s)
	* @param [in] maxWA 最大角加速度(°/s2)
	* @return 错误码
	*/
	errno_t ImpedanceControlStartStop(int status, int workSpace, double forceThreshold[6], double m[6], double b[6], double k[6], double maxV, double maxVA, double maxW, double maxWA);

	/**
	 * @brief 设置拖动开启前负载力检测
	 * @param [in] flag 0-关闭；1-开启
	 * @return 错误码
	 */
	errno_t SetTorqueDetectionSwitch(uint8_t flag);

	/**
	* @brief 根据编号获取工具坐标系
	* @param [in] id 工具坐标系编号
	* @param [out] coord 坐标系数值
	* @param [out] type 工具类型 0-工具；1-传感器
	* @param [out] install 安装位置 0-机器人末端；1-机器人外部
	* @param [out] toolID 工具ID 
	* @param [out] loadNo 负载编号
	* @return 错误码
	*/
	errno_t GetToolCoordWithID(int id, DescPose& coord, int& type, int& install, int& toolID, int& loadNo);

	/**
	* @brief 根据编号获取工件坐标系
	* @param [in] id 工件坐标系编号
	* @param [out] coord 坐标系数值
	* @param [out] refFrame 参考坐标系
	* @return 错误码
	*/
	errno_t GetWObjCoordWithID(int id, DescPose& coord, int& refFrame);

	/**
	* @brief 根据编号获取外部工具坐标系
	* @param [in] id 外部工具坐标系编号，20-39对应外部工具坐标系0-19
	* @param [out] coord 机器人外部固定工具TCP位姿
	* @param [out] tcoord 机器人末端安装工件坐标系位姿
	* @return 错误码
	*/
	errno_t GetExToolCoordWithID(int id, DescPose& coord, DescPose& tcoord);

	/**
	* @brief 根据编号获取扩展轴坐标系
	* @param [in] id 外部工具坐标系编号
	* @param [out] coord 坐标系数值
	* @param [out] axisCoordNum 扩展轴号；bit0-bit3对应扩展轴1-扩展轴4；如axisCoordNum值为3,对应应用扩展轴[1，2]
	* @param [out] calibFlag 标定标志；0-未标定；1-已标定
	* @return 错误码
	*/
	errno_t GetExAxisCoordWithID(int id, DescPose& coord, int& axisCoordNum, int& calibFlag);

	/**
	* @brief 根据编号获取负载质量及质心
	* @param [in] id 负载编号
	* @param [out] weight 负载质量
	* @param [out] cog 负载质心
	* @return 错误码
	*/
	errno_t GetTargetPayloadWithID(int id, double& weight, DescTran& cog);

	/**
	* @brief 获取当前工具坐标系
	* @param [out] coord 坐标系数值
	* @return 错误码
	*/
	errno_t GetCurToolCoord(DescPose& coord);

	/**
	* @brief 获取当前工件坐标系
	* @param [out] coord 坐标系数值
	* @return 错误码
	*/
	errno_t GetCurWObjCoord(DescPose& coord);

	/**
	* @brief 获取当前外部工具坐标系
	* @param [out] coord 坐标系数值
	* @return 错误码
	*/
	errno_t GetCurExToolCoord(DescPose& coord);

	/**
	* @brief 获取当前扩展轴坐标系
	* @param [out] coord 坐标系数值
	* @return 错误码
	*/
	errno_t GetCurExAxisCoord(DescPose& coord);

	/**
	 * @brief 机器人操作系统升级(LA控制箱)
	 * @param [in] filePath 操作系统升级包全路径
	 * @return  错误码
	 */
	errno_t KernelUpgrade(std::string filePath);

	/**
	 * @brief 获取机器人操作系统升级结果(LA控制箱)
	 * @param [out] result 升级结果：0:成功；-1:失败
	 * @return  错误码
	 */
	errno_t GetKernelUpgradeResult(int& result);

	/**
	 * @brief 设置自定义摆动参数
	 * @param [in] id 自定义摆动编号：0-2
	 * @param [in] pointNum 摆动点位个数 0-10
	 * @param [in] point 移动端点数据x,y,z
	 * @param [in] stayTime 摆动停留时间ms
	 * @param [in] frequency 摆动频率 Hz
	 * @param [in] incStayType 等待模式：0-周期不包含等待时间；1-周期包含等待时间
	 * @param [in] stationary 摆动位置等待：0-等待时间内继续运动；1-等待时间内位置静止
	 * @return  错误码
	 */
	errno_t CustomWeaveSetPara(int id, int pointNum, DescTran point[10], double stayTime[10], double frequency, int incStayType, int stationary);

	/**
	 * @brief 获取自定义摆动参数
	 * @param [in] id 自定义摆动编号：0-2
	 * @param [out] pointNum 摆动点位个数 0-10
	 * @param [out] point 移动端点数据x,y,z
	 * @param [out] stayTime 摆动停留时间ms
	 * @param [out] frequency 摆动频率 Hz
	 * @param [out] incStayType 等待模式：0-周期不包含等待时间；1-周期包含等待时间
	 * @param [out] stationary 摆动位置等待：0-等待时间内继续运动；1-等待时间内位置静止
	 * @return  错误码
	 */
	errno_t CustomWeaveGetPara(int id, int& pointNum, DescTran point[10], double stayTime[10], double& frequency, int& incStayType, int& stationary);

	/**
	 * @brief 关节扭矩传感器灵敏度标定功能开启
	 * @param [in] status 0-关闭；1-开启
	 * @return  错误码
	 */
	errno_t JointSensitivityEnable(int status);

	/**
	 * @brief 获取关节扭矩传感器灵敏度标定结果
	 * @param [out] calibResult j1~j6关节灵敏度[0-1]
	 * @param [out] linearityn j1~j6关节线性度[0-1]
	 * @return 错误码
	 */
	errno_t JointSensitivityCalibration(double calibResult[6], double linearity[6]);

	/**
	 * @brief 关节扭矩传感器灵敏度数据采集
	 * @return 错误码
	 */
	errno_t JointSensitivityCollect();

	errno_t Sleep(int ms);

	/**
	 * @brief 清空运动指令队列
	 * @return 错误码
	 */
	errno_t MotionQueueClear();

	/**
	 * @brief 获取机器人8个从站端口错误帧数
	 * @param [out] inRecvErr 输入接收错误帧数 
	 * @param [out] inCRCErr 输入CRC错误帧数 
	 * @param [out] inTransmitErr 输入转发错误帧数 
	 * @param [out] inLinkErr 输入链接错误帧数 
	 * @param [out] outRecvErr 输出接收错误帧数
	 * @param [out] outCRCErr 输出CRC错误帧数
	 * @param [out] outTransmitErr 输出转发错误帧数
	 * @param [out] outLinkErr 输出链接错误帧数
	 * @return 错误码
	 */
	errno_t GetSlavePortErrCounter(int inRecvErr[8], int inCRCErr[8], int inTransmitErr[8], int inLinkErr[8],
								   int outRecvErr[8], int outCRCErr[8], int outTransmitErr[8], int outLinkErr[8]);

	/**
	 * @brief 从站端口错误帧清零
	 * @param [in] slaveID 从站编号0~7
	 * @return 错误码
	 */
	errno_t SlavePortErrCounterClear(int slaveID);

	/**
	 * @brief 设置各轴速度前馈系数
	 * @param [in] radio 各轴速度前馈系数
	 * @return 错误码
	 */
	errno_t SetVelFeedForwardRatio(double radio[6]);

	/**
	 * @brief 获取各轴速度前馈系数
	 * @param [out] radio 各轴速度前馈系数
	 * @return 错误码
	 */
	errno_t GetVelFeedForwardRatio(double radio[6]);

	/**
	 * @brief 机器人MCU日志生成
	 * @return 错误码
	 */
	errno_t RobotMCULogCollect();

	/**
	 * @brief 移动到相贯线起始点
	 * @param [in] mainPoint 主管6个示教点的笛卡尔位姿
	 * @param [in] piecePoint 辅管6个示教点的笛卡尔位姿
	 * @param [in] tool 工具坐标系编号
	 * @param [in] wobj 工件坐标系编号
	 * @param [in] vel 速度百分比
	 * @param [in] acc 加速度百分比
	 * @param [in] ovl 速度缩放因子
	 * @param [in] oacc 加速度缩放因子
	 * @param [in] moveType 运动类型; 0-PTP；1-LIN
	 * @return 错误码
	 */
	errno_t MoveToIntersectLineStart(DescPose mainPoint[6], DescPose piecePoint[6], int tool, int wobj, double vel, double acc, double ovl, double oacc, int moveType);

	/**
	 * @brief 移动到相贯线起始点
	 * @param [in] mainPoint 主管6个示教点的笛卡尔位姿
	 * @param [in] mainExaxisPos 主管6个示教点扩展轴位置
	 * @param [in] piecePoint 辅管6个示教点的笛卡尔位姿
	 * @param [in] pieceExaxisPos 拼接管6个示教点扩展轴位置
	 * @param [in] extAxisFlag 是否启用扩展轴；0-不启用；1-启用
	 * @param [in] exaxisPos 起点扩展轴位置
	 * @param [in] tool 工具坐标系编号
	 * @param [in] wobj 工件坐标系编号
	 * @param [in] vel 速度百分比
	 * @param [in] acc 加速度百分比
	 * @param [in] ovl 速度缩放因子
	 * @param [in] oacc 加速度缩放因子
	 * @param [in] moveType 运动类型; 0-PTP；1-LIN
	 * @param [in] moveDirection 运动方向；0-顺时针；1-逆时针
	 * @param [in] offset 偏移量
	 * @return 错误码
	 */
	errno_t MoveToIntersectLineStart(DescPose mainPoint[6], ExaxisPos mainExaxisPos[6], DescPose piecePoint[6], ExaxisPos pieceExaxisPos[6], int extAxisFlag, ExaxisPos exaxisPos, int tool, int wobj, double vel, double acc, double ovl, double oacc, int moveType, int moveDirection, DescPose offset);

	/**
	 * @brief 相贯线运动
	 * @param [in] mainPoint 主管6个示教点的笛卡尔位姿
	 * @param [in] piecePoint 辅管6个示教点的笛卡尔位姿
	 * @param [in] tool 工具坐标系编号
	 * @param [in] wobj 工件坐标系编号
	 * @param [in] vel 速度百分比
	 * @param [in] acc 加速度百分比
	 * @param [in] ovl 速度缩放因子
	 * @param [in] oacc 加速度缩放因子
	 * @param [in] moveDirection 运动方向; 0-顺时针；1-逆时针
	 * @return 错误码
	 */
	errno_t MoveIntersectLine(DescPose mainPoint[6], DescPose piecePoint[6], int tool, int wobj, double vel, double acc, double ovl, double oacc, int moveDirection);

	/**
	 * @brief 相贯线运动
	 * @param [in] mainPoint 主管6个示教点的笛卡尔位姿
	 * @param [in] mainExaxisPos 主管6个示教点扩展轴位置
	 * @param [in] piecePoint 辅管6个示教点的笛卡尔位姿
	 * @param [in] pieceExaxisPos 拼接管6个示教点扩展轴位置
	 * @param [in] extAxisFlag 是否启用扩展轴；0-不启用；1-启用
	 * @param [in] exaxisPos 起点扩展轴位置
	 * @param [in] tool 工具坐标系编号
	 * @param [in] wobj 工件坐标系编号
	 * @param [in] vel 速度百分比
	 * @param [in] acc 加速度百分比
	 * @param [in] ovl 速度缩放因子
	 * @param [in] oacc 加速度缩放因子
	 * @param [in] moveDirection 运动方向; 0-顺时针；1-逆时针
	 * @param [in] offset 偏移量
	 * @return 错误码
	 */
	errno_t MoveIntersectLine(DescPose mainPoint[6], ExaxisPos mainExaxisPos[6], DescPose piecePoint[6], ExaxisPos pieceExaxisPos[6], int extAxisFlag, ExaxisPos exaxisPos[4], int tool, int wobj, double vel, double acc, double ovl, double oacc, int moveDirection, DescPose offset);
	/**
	 * @brief 获取关节扭矩传感器迟滞误差
	 * @param [out] hysteresisError j1~j6关节迟滞误差
	 * @return 错误码
	 */
	errno_t JointHysteresisError(double hysteresisError[6]);

	/**
	 * @brief 获取关节扭矩传感器重复精度
	 * @param [out] repeatability j1~j6关节扭矩传感器重复精度
	 * @return 错误码
	 */
	errno_t JointRepeatability(double repeatability[6]);

	/**
	 * @brief 设置关节力传感器参数
	 * @param [in] M J1-J6质量系数[0.001 ~ 10]
	 * @param [in] B J1-J6阻尼系数[0.001 ~ 10]
	 * @param [in] K J1-J6刚度系数[0.001 ~ 10]
	 * @param [in] threshold 力控制阈值，Nm
	 * @param [in] sensitivity 灵敏度,Nm/V,[0 ~ 10]
	 * @param [in] setZeroFlag 功能开启标志位；0-关闭；1-开启；2-位置1记录零点；3-位置2记录零点
	 * @return 错误码
	 */
	errno_t SetAdmittanceParams(double M[6], double B[6], double K[6], double threshold[6], double sensitivity[6], int setZeroFlag);

	/**
	 * @brief 开启力矩补偿功能及补偿系数
	 * @param [in] status 开关，0-关闭；1-开启
	 * @param [in] torqueCoeff J1-J6力矩补偿系数[0-1]
	 * @return 错误码
	 */
	errno_t SetCoderCompenParams(int status, double torqueCoeff[6]);

	/**
	 * @brief 光电传感器TCP标定-计算工具RPY
	 * @param [in] Btool 机器人笛卡尔位置
	 * @param [in] Etool 当前工具坐标系数值
	 * @param [in] senser 当前传感器坐标系数值(暂未开放)
	 * @param [in] radius 圆周运动半径mm(暂未开放)
	 * @param [in] dz 沿基座标系z轴负方向运动距离；当dz = 10000时，函数直接返回工具RPY
	 * @param [out] TCPRPY 工具RPY数值
	 * @return 错误码
	 */
	errno_t TCPComputeRPY(DescPose Btool, DescPose Etool, DescPose sensor, double radius, double dz, Rpy& TCPRPY);

	/**
	 * @brief 光电传感器TCP标定-计算工具XYZ
	 * @param [in] select 0-计算工具TCP；1-计算传感器原点；2-计算传感器姿态；3-直接返回工具TCP；4-记录当前工件坐标系和工具坐标系
	 * @param [in] originDirection 0-X方向；1-Y方向；2-Z方向
	 * @param [in] pos1 机器人笛卡尔位置1
	 * @param [in] pos2 机器人笛卡尔位置2
	 * @param [in] pos3 机器人笛卡尔位置3
	 * @param [in] pos4 机器人笛卡尔位置4
	 * @param [out] TCP 工具XYZ数值
	 * @return 错误码
	 */
	errno_t TCPComputeXYZ(int select, double originDirection, DescTran pos1, DescTran pos2, DescTran pos3, DescTran pos4, DescTran& TCP);

	/**
	 * @brief 光电传感器TCP标定-开始记录末端法兰中心位置
	 * @return 错误码
	 */
	errno_t TCPRecordFlangePosStart();

	/**
	 * @brief 光电传感器TCP标定-停止记录末端法兰中心位置
	 * @return 错误码
	 */
	errno_t TCPRecordFlangePosEnd();

	/**
	 * @brief 光电传感器TCP标定-获取末端工具中心点位置
	 * @param [out] TCP 工具中心点位置(x,y,z)
	 * @return 错误码
	 */
	errno_t TCPGetRecordFlangePos(DescTran& TCP);

	/**
	 * @brief 光电传感器TCP标定
	 * @param [in] luaPath 自动标定lua程序路径：QX版本机器人-"/fruser/FR_CalibrateTheToolTcp.lua";LA版本机器人-"/usr/local/etc/controller/lua/FR_CalibrateTheToolTcp.lua"
	 * @param [in] offsetX 示教点偏移(x,y,z)mm
	 * @param [out] TCP 标定后的工具坐标系(x,y,z,rx,ry,rz)
	 * @return 错误码
	 */
	errno_t PhotoelectricSensorTCPCalibration(std::string luaPath, DescTran offset, DescPose& TCP);

	/**
	 * @brief 原地空运动
	 * @return 错误码
	 */
	errno_t MoveStationary();

	/**
	 * @brief 等待原地空运动完成
	 * @return 错误码
	 */
	errno_t WaitStationaryMotionDone();

	/**
	 * @brief 获取lua程序错误行号和错误码
	 * @param [out] errLinNum lua程序执行错误行号
	 * @param [out] luaErrCode lua程序执行错误码
	 * @return 错误码
	 */
	errno_t GetProgramRunErrCode(int& errLinNum, int& luaErrCode);

	/**
	* @brief 开启末端通用透传功能
	* @param [in] 使能，0-关闭，1-开启
	* @return  错误码
	*/
	errno_t SetAxleGenComEnable(int mode);

	/**
	* @brief 按长度获取周期数据
	* @param [in] len，返回的长度
	* @return  错误码
	*/
	errno_t GetAxleGenComCycleData(int len, int cycleData[130]);

	/**
	* @brief 末端发送非周期数据并等待应答
	* @param [in] len_snd 发送的长度
	* @param [in] sndBuff 发送数据
	* @param [in] len_rcv 选择接受的长度
	* @param [out] rcvBuff 应答的数据
	* @return  错误码
	*/
	errno_t SndRcvAxleGenComCmdData(int lenSnd, int sndBuff[130], int lenRcv, int rcvData[130]);

	/**
	* @brief 设置端口通讯断开时停止机器人运行
	* @param [in] pordID 端口编号 0-8080；1-8083；2-20002；3-20004
	* @param [in] enable 0-关闭；1-开启
	* @param [in] confirmTime 通讯中断确认时长(ms)[0-5000]
	* @return  错误码
	*/
	errno_t SetRobotStopOnComDisc(int pordID, bool enable, int confirmTime);

	/**
	* @brief 获取端口通讯断开时停止机器人运行参数
	* @param [in] pordID 端口编号 0-8080；1-8083；2-20002；3-20004
	* @param [out] enable 0-关闭；1-开启
	* @param [out] confirmTime 通讯中断确认时长(ms)[0-5000]
	* @return  错误码
	*/
	errno_t GetRobotStopOnComDisc(int pordID, bool &enable, int &confirmTime);

	/**
	 * @brief UDP扩展轴定位完成时间设置
	 * @param [in] time 定位完成时间[ms]
	 * @return 错误码
	 */
	errno_t SetExAxisCmdDoneTime(double time);

	/**
	 * @brief UDP发送一帧指令
	 * @param [in] frame 发送数据帧字符串如：/f/bIII20III303III7IIIMode(0)III/b/f
	 * @return 错误码
	 */
	errno_t SendUDPFrame(std::string frame);

	/**
	 * @brief 设置SDK通过UDP发送指令的执行结果回调函数
	 * @param [in] CallBack 回调函数；comType-指令结果通讯回复类型0-TCP，1-UDP；count-指令回复帧计数；cmdID-指令编号；contentLen-数据长度；content-数据内容
	 * @return 错误码
	 */
	errno_t SetCmdRpyCallback(void (*CallBack)(int comType, int count, int cmdID, int contentLen, std::string content));

	/**
	 * @brief 设置安全速度参数
	 * @param [in] enable 0-关；1-手动模式启用；2-所有模式启用
	 * @param [in] maxTCPVel 限制最大TCP速度;[0-1000]mm/s
	 * @param [in] strategy 超速后策略；0-停止报警；1-自动限速；2-停止报警并去使能
	 * @param [in] maxJointVel 6个关节最大速度(°/s) 默认为45°/s
	 * @return 错误码
	 */
	errno_t SetVelReducePara(int enable, double maxTCPVel, int strategy, std::vector<double> maxJointVel = {45.0, 45.0, 45.0, 45.0, 45.0, 45.0});

	/**
	 * @brief 定点摆动开始
	 * @param [in] weaveNum 摆动编号[0-7]
	 * @param [in] mode 0-工具坐标系；1-参考点
	 * @param [in] refPoint 参考点笛卡尔坐标[x,y,z,a,b,c]
	 * @param [in] weaveTime 摆动时间[s]
	 * @return 错误码
	 */
	errno_t OriginPointWeaveStart(int weaveNum, int mode, DescPose refPoint, double weaveTime);

	/**
	 * @brief 定点摆动结束
	 * @return 错误码
	 */
	errno_t OriginPointWeaveEnd();

	/**
	 * @brief 设置用户自定义机器人末端灯色
	 * @param [in] r 末端红灯控制；0-灭；1-亮
	 * @param [in] g 末端绿灯控制；0-灭；1-亮
	 * @param [in] b 末端蓝灯控制；0-灭；1-亮
	 * @return 错误码
	 */
	errno_t SetUserLEDColor(bool r, bool g, bool b);

	/**
	 * @brief 配置机器人CNDE状态反馈
	 * @param [in] states 可配置状态列表
	 * @param [in] period 状态反馈周期[4-1000]ms
	 * @return 错误码
	 */
	errno_t SetRobotRealtimeStateConfig(std::vector<RobotState> states, int period);

	/**
	 * @brief CNDE状态配置添加一个机器人状态
	 * @param [in] state 可配置状态
	 * @return 错误码
	 */
	errno_t AddRobotRealtimeState(RobotState state);

	/**
	 * @brief CNDE状态配置删除一个机器人状态
	 * @param [in] state 可配置状态
	 * @return 错误码
	 */
	errno_t DeleteRobotRealtimeState(RobotState state);


	/**
	 * @brief 设置CNDE状态反馈周期
	 * @param [in] period 可配置状态反馈周期[4-1000]ms
	 * @return 错误码
	 */
	errno_t SetRobotRealtimeStatePeriod(int period);


	/**
	 * @brief 获取当前CNDE状态反馈所有状态集合和周期
	 * @param [out] states 可配置状态列表
	 * @param [out] period 可配置状态反馈周期
	 * @return 错误码
	 */
	errno_t GetRobotRealtimeStateConfig(std::vector<RobotState>& states, int& period);

	/**
	 * @brief  关节空间速度伺服模式运动
	 * @param  [in] joint_pos  6个目标关节速度,单位deg/s
	 * @param  [in] axisPos  4个外部轴速度,单位deg/s
	 * @param  [in] acc  加速度百分比，范围[0~100],暂不开放，默认为0
	 * @param  [in] vel  速度百分比，范围[0~100]，暂不开放，默认为0
	 * @param  [in] cmdT  指令下发周期，单位s，建议范围[0.001~0.0016]
	 * @param  [in] filterT 滤波时间，单位s，暂不开放，默认为0
	 * @param  [in] gain  目标位置的比例放大器，暂不开放，默认为0
	 * @param  [in] id servoJ指令ID,默认为0
	 * @param[in] comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoJV(double jointVel[6], double exisVel[4], float acc, float vel, float cmdT, float filterT, float gain, int id = 0, int comType = 0);

	/**
	 * @brief 关节MIT控制开始
	 * @param [in]  comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoMITStart(int comType = 0);

	/**
	 * @brief 关节MIT控制结束
	 * @param [in]  comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	 * @return  错误码
	 */
	errno_t ServoMITEnd(int comType = 0);

	/**
	* @brief 关节MIT控制
	* @param [in] posGain j1~j6关节位置增益
	* @param [in] desPos j1~j6关节期望位置 单位:deg
	* @param [in] velGain j1~j6关节速度增益
	* @param [in] desVel j1~j6关节期望速度 单位:deg/s
	* @param [in] torque_ff j1~j6前馈力矩 单位:Nm
	* @param [in] interval 指令周期，单位s，范围[0.001~0.008]
	* @param [in]  comType 指令下发类型；0-xmlrpc；1-UDP(对应机器人20007端口)
	* @return 错误码
	*/
	errno_t ServoMIT(double posGain[6], double desPos[6], double velGain[6], double desVel[6], double torque_ff[6], double interval, int comType = 0);

	/**
	 * @brief 写入激光焊机10个工艺组中某一个的配置参数并配置给焊机
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[in] num 需要设置的组号（1~10）
	 * @param[in] scanSpeed 扫描速度
	 * @param[in] scanWidth 扫描宽度
	 * @param[in] peakPower 峰值功率
	 * @param[in] dutyCycle 占空比
	 * @param[in] freq 频率
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingParam(int io_type, int num, int scanSpeed, int scanWidth,
		int peakPower, int dutyCycle, int freq);

	/**
	 * @brief 设置激光焊接开始停止
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[in] status 控制字 0-收光 1-出光
	 * @param[in] max_waittime 最大等待时间，单位毫秒，默认10000
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingStartEnd(int io_type, int status, int max_waittime = 10000);

	/**
	 * @brief 激光焊机使能去使能
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[in] status 0-去使能 1-使能
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingEnable(int io_type, int status);

	/**
	 * @brief 激光焊机故障复位
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[in] status 控制字 0-无效 1-故障复位
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t ResetLaserWeldingErr(int io_type, int status);

	/**
	 * @brief 获取激光焊机运行状态
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[out] status 控制字 0-停机 1-运行
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t GetLaserWeldingRunningState(int io_type, int& status);

	/**
	 * @brief 获取激光焊机故障状态
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[out] status 0-无故障 1-存在故障
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t GetLaserWeldingErrState(int io_type, int& status);

	/**
	 * @brief 获取激光焊机10个工艺组中某一个的配置参数
	 * @param[in] num 需要设置的组号（1~10）
	 * @param[out] scanSpeed 扫描速度
	 * @param[out] scanWidth 扫描宽度
	 * @param[out] peakPower 峰值功率
	 * @param[out] dutyCycle 占空比
	 * @param[out] freq 频率
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t GetLaserWeldingParamTarget(int num, int& scanSpeed, int& scanWidth, int& peakPower, int& dutyCycle, int& freq);

	/**
	 * @brief 获取当前激光焊机生效的配置参数
	 * @param[in] io_type 通信类型 0-IO 1-UDP
	 * @param[out] scanSpeed 扫描速度
	 * @param[out] scanWidth 扫描宽度
	 * @param[out] peakPower 峰值功率
	 * @param[out] dutyCycle 占空比
	 * @param[out] freq 频率
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t GetLaserWeldingParamActual(int io_type, int& scanSpeed, int& scanWidth, int& peakPower, int& dutyCycle, int& freq);

	/**
	 * @brief 配置激光焊机扩展IO使能DO端口
	 * @param[in] ctrlModeDONum 激光焊机使能的扩展DO端口号
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingEnableExtDoNum(int ctrlModeDONum);

	/**
	 * @brief 配置激光焊机扩展IO启动DO端口
	 * @param[in] ctrlModeDONum 激光焊机启动（出光收光）的扩展DO端口号
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingStartExtDoNum(int ctrlModeDONum);

	/**
	 * @brief 配置激光焊机扩展IO故障复位DO端口
	 * @param[in] ctrlModeDONum 激光焊机故障复位的扩展DO端口号
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingErrResetExtDoNum(int ctrlModeDONum);

	/**
	 * @brief 配置激光焊机扩展IO运行状态（出光状态）DI端口
	 * @param[in] diNum 配置激光焊机运行状态（出光状态）扩展DI端口
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingRunningStateExtDiNum(int diNum);

	/**
	 * @brief 配置激光焊机扩展IO故障状态DI端口
	 * @param[in] diNum 配置激光焊机故障状态扩展DI端口
	 * @return 错误码，0表示成功，非0表示失败
	 */
	errno_t SetLaserWeldingErrStateExtDiNum(int diNum);

	/**
	 * @brief  控制灵巧手运动
	 * @param  [in] idstart  起始从站号
	 * @param  [in] slaveNum  数量
	 * @param  [in] pos  位置数组，长度16，范围(-360~360)
	 * @param  [in] speed  速度百分比数组，长度16，范围[0~100]
	 * @param  [in] force  力矩百分比数组，长度16，范围[0~100]
	 * @param  [in] max_time  最大等待时间，范围[0~30000]，单位ms
	 * @return  错误码，成功返回0
	 */
	errno_t SetDexterousHandsMove(int idstart, int slaveNum, double pos[16], int speed[16], int force[16], int max_time);

	/**
	 * @brief  控制灵巧手复位激活
	 * @param  [in] id  从站号
	 * @param  [in] act  0-复位 1-激活
	 * @return  错误码，成功返回0
	 */
	errno_t SetDexterousHandsAct(int id, int act);

	/**
	 * @brief  清除灵巧手错误
	 * @return  错误码，成功返回0
	 */
	errno_t ClearDexterousHandsError();

	/**
	 * @brief 设置启用灵巧手动作控制功能
	 * @param [in] id 灵巧手设备编号
	 * @param [in] func 0-夹持触发、1-夹爪初始化、2-位置设置、3-速度设置、4-力矩设置、6-读夹爪状态、
					7-读初始化状态、8-读故障码、9-读位置、10-读速度、11-读力矩、12-旋转圈数设置、13-旋转速度设置、
					14-旋转力矩设置、15-读旋转夹爪状态、16-读旋转初始化状态、17-读旋转圈数、18-读旋转速度、
					19-读旋转力矩、20-多轴同步运动设置、21-故障清除指令、22-单轴运行状态、23-所有轴运行状态
	 * @return  错误码
	 */
	errno_t SetDexterousHandsFunc(int id, int func[32]);

	/**
	 * @brief 获取启用灵巧手动作控制功能
	 * @param [in] id 灵巧手设备编号
	 * @param [out] func 0-夹持触发、1-夹爪初始化、2-位置设置、3-速度设置、4-力矩设置、6-读夹爪状态、
					7-读初始化状态、8-读故障码、9-读位置、10-读速度、11-读力矩、12-旋转圈数设置、13-旋转速度设置、
					14-旋转力矩设置、15-读旋转夹爪状态、16-读旋转初始化状态、17-读旋转圈数、18-读旋转速度、
					19-读旋转力矩、20-多轴同步运动设置、21-故障清除指令、22-单轴运行状态、23-所有轴运行状态
	 * @return  错误码
	 */
	errno_t GetDexterousHandsFunc(int id, int func[32]);

	/**
	 * @brief 工件坐标系点位转换开始
	 * @param [in] workpieceID 工件号[0-14]
	 * @return 错误码，成功返回0
	 */
	errno_t WorkPieceTrsfStart(int workpieceID);

	/**
	 * @brief 工件坐标系点位转换结束
	 * @return 错误码，成功返回0
	 */
	errno_t WorkPieceTrsfEnd();

	/**
	 * @brief 获取安全配置参数校验和
	 * @param [out] status 校验状态，0-有效，1-校验中，2-校验失败
	 * @param [out] checksum 校验和 8位16进制
	 * @return  错误码
	 */
	errno_t GetSafetyParamsCheckSum(int& status, uint32_t& checksum);

	/**
	* @brief 安全操作密码校验
	* @param [in] status 校验，0-开启，1-关闭
	* @param [in] password 密码
	* @return 错误码
	*/
	errno_t SafetyOPPasswordCheck(int status, std::string password);

	/**
	 * @brief 等待夹爪运动状态
	 * @param [in] status 0-运动未完成，1-运动完成未检测到物体，2-运动完成检测到物体，3-运动完成检测到物体掉落
	 * @param [in] timeout 超时时间（ms） -1永久等待
	 * @param [in] strategy 0-停止报错，1-继续运行
	 * @param [in] type 0-平行夹爪，1-旋转夹爪
	 * @return 错误码
	 */
	errno_t GripperWaitMotionDone(int status, int timeout, int strategy, int type);

	/**
	 * @brief 安全双通道CI功能配置
	 * @param [in] ID 双通道ID; [0-3]
	 * @param [in] config 功能配置; 0-无配置; 201-外部急停输入信号1; 202-外部急停输入信号2; 203-一级缩减模式; 204-二级缩减模式; 205-三级缩减模式;
								   206-常规停止; 207-安全墙1; 208-安全墙2; 209-安全墙3; 210-安全墙4; 211-安全墙5; 212-安全墙6; 213-安全墙7;
								   214-安全墙8; 215-安全停止重置;
	 * @return 错误码
	 */
	errno_t SetSafetyDIConfig(int ID, int config);

	/**
	 * @brief 安全双通道CO功能配置
	 * @param [in] ID 双通道ID; [0-3]
	 * @param [in] config 功能配置; 0-无配置; 201-急停输出信号1; 202-急停输出信号2; 203-安全状态输出; 204-保护性停止状态输出; 205-机器人运动中;
								   206-机器人缩减模式; 207-机器人非缩减模式;
	 * @return 错误码
	 */
	errno_t SetSafetyDOConfig(int ID, int config);

	/**
	 * @brief 切换手动高速模式
	 * @param [in] state 0-退出手动高速；1-进入手动高速
	 * @return 错误码
	 */
	errno_t HiSpeedManualSwitch(int state);


	/**
	* @brief 获取当前上位机系统时间并发送给机器人，同步系统时间（由于QNX系统限制，同步精度为分钟级）
	* @return 错误码
	*/
	errno_t SetRobotTime();

	/**
	 * @brief 设置TLS加密证书路径
	 * @param [in] certPath  证书路径；为空时默认为可执行文件所在目录下的证书；证书名称：ca.crt;client.crt;client.key
	 * @return 错误码
	 */
	errno_t MtlsLink(std::string certPath = "");

	/**
	* @brief 通过 TCP 8080 发送自定义指令帧（mTLS 模式下自动经加密通道）
	* @param [in] frame 完整指令帧，如 "/f/bIII52III236III7IIIMode(0)III/b/f"
	* @return 错误码
	*/
	errno_t SendTCPFrame(std::string frame);

	/**
	* @brief 即时设置物理速度
	* @param [in] speed 物理速度值, mm/s
	* @return 错误码
	*/
	errno_t SetPhySpeedInstant(double speed);

	/**
	* @brief 获取机器人指令协议服务端TLS加密使能状态
	* @param [out] enable 0-未使能；1-使能
	* @return 错误码
	*/
	errno_t GetTLSEnableState(bool& enable);

	/**
	* @brief 数据备份包上传升级
	* @param [in] filePath 上传数据备份包文件路径；D://zUP/fr_user_data.tar.gz
	* @param [in] isSafetyParamUpgrade 是否升级安全配置参数
	* @param [in] pwd 安全密码
	* @return 错误码
	*/
	errno_t DataPackageUpgrade(std::string filePath, bool isSafetyParamUpgrade = false, std::string pwd = "");

	/**
	* @brief 获取数据备份包升级进度百分比
	* @param [out] progress 升级进度百分比[0-100], -1:升级失败
	* @return 错误码
	*/
	errno_t GetDataPackageUpgradeProgress(int& progress);

	/**
	* @brief 获取关节全参数升级进度百分比
	* @param [out] progress 升级进度百分比[0-100], -1:升级失败
	* @return 错误码
	*/
	errno_t GetJointAllParamUpgradeProgress(int& progress);

	/**
	 * @brief 获取机器人DH补偿模型
	 * @param [out] mode 0-DH1.0；1-DH2.0
	 * @return 错误码
	 */
	errno_t GetDHCompenMode(int& mode);

	/**
	 * @brief 获取机器人DH2.0参数
	 * @param [out] d 连杆偏距(mm)
	 * @param [out] a 连杆长度(mm)
	 * @param [out] alpha 连杆扭角(°)
	 * @param [out] beta 连杆偏角(°)
	 * @param [out] theta 关节零位(°)
	 * @return 错误码
	 */
	errno_t GetDHAllParam(double d[6], double a[6], double alpha[6], double beta[6], double theta[6]);

	/**
	* @brief 设置焊接类型
	* @param [in] type 0-电弧焊；1-激光焊
	* @return 错误码
	*/
	errno_t SetWeldType(int type);

	/**
	* @brief 设置焊机厂商
	* @param [in] value 101-麦格米特；102-OTC；103-松下；104-米勒；1001-everlast激光焊
	* @return 错误码
	*/
	errno_t SetWeldCompany(int value);

	/**
	* @brief 设置送丝速度
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [in] status 送丝速度值
	* @return 错误码
	*/
	errno_t SetWeldWFS(int io_type, double status);

	/**
	* @brief 设置焊接弧长
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [in] status 弧长
	* @return 错误码
	*/
	errno_t SetWeldArcLen(int io_type, int status);

	/**
	* @brief 设置电弧控制值
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [in] status 电弧控制值
	* @return 错误码
	*/
	errno_t SetWeldArcCtrl(int io_type, int status);

	/**
	* @brief 设置程序槽号
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [in] status 程序槽号值
	* @return 错误码
	*/
	errno_t SetWeldSlot(int io_type, int status);

	/**
	* @brief 设置"禁止焊接"DO
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [in] status 0-关闭"禁止焊接"；1-开启"禁止焊接"
	* @return 错误码
	*/
	errno_t SetWeldDisable(int io_type, int status);

	/**
	* @brief 设置送丝速度UDP自定义控制字序号
	* @param [in] udpNum UDP自定义控制字序号，默认44
	* @return 错误码
	*/
	errno_t SetweldWFSUdpNum(int udpNum);

	/**
	* @brief 设置弧长UDP自定义控制字序号
	* @param [in] udpNum UDP自定义控制字序号，默认45
	* @return 错误码
	*/
	errno_t SetWeldArcLenUdpNum(int udpNum);

	/**
	* @brief 设置电弧控制UDP自定义控制字序号
	* @param [in] udpNum UDP自定义控制字序号，默认46
	* @return 错误码
	*/
	errno_t SetWeldArcCtrlUdpNum(int udpNum);

	/**
	* @brief 设置程序槽号UDP自定义控制字序号
	* @param [in] udpNum UDP自定义控制字序号，默认47
	* @return 错误码
	*/
	errno_t SetWeldSlotUdpNum(int udpNum);

	/**
	* @brief 设置"禁止焊接"UDP扩展DO序号
	* @param [in] DONum UDP扩展DO序号，默认18
	* @return 错误码
	*/
	errno_t SetWeldDisableExtDoNum(int DONum);

	/**
	* @brief 设置"协同状态"UDP扩展DI序号
	* @param [in] DINum UDP扩展DI序号，默认-1不启用
	* @return 错误码
	*/
	errno_t SetWeldSynStateExtDINum(int DINum);

	/**
	* @brief 获取"协同状态"
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [out] synState 0-非协同；1-协同
	* @return 错误码
	*/
	errno_t GetWeldSynState(int io_type, int& synState);

	/**
	* @brief 设置"送丝速度"UDP自定义状态字序号
	* @param [in] udpNum UDP自定义状态字序号，默认47
	* @return 错误码
	*/
	errno_t SetWeldWfsFeedbackUdpNum(int udpNum);

	/**
	* @brief 获取"送丝速度"当前值
	* @param [in] io_type 0-IO；1-UDP；2-modbusTCP
	* @param [out] weldWfsFdbk 当前送丝速度
	* @return 错误码
	*/
	errno_t GetWeldWfsFeedback(int io_type, double& weldWfsFdbk);

	/**
	* @brief 设置启用末端吸盘动作控制功能码
	* @param [in] id 站号
	* @param [in] func 功能码数组，长度16，下标0~15对应Bit0~Bit15：
	* 0-吸盘初始化；1-设置通道一最大真空度；2-设置通道一最小真空度；
	* 3-设置通道二最大真空度；4-设置通道二最小真空度；5-读通道一状态；6-读通道二状态；
	* 7-读初始化状态；8-读故障码；9-读通道一实际真空度；10-读通道二实际真空度；
	* 11-通道一控制使能；12-通道二控制使能；
	* 每项 0-不启用；1-启用
	* @return 错误码
	*/
	errno_t SetAxleSuckerFunc(int id, const std::vector<int>& func);

	/**
	* @brief 获取末端吸盘动作控制功能码
	* @param [in] id 站号
	* @param [out] func 功能码数组，长度16，下标0~15对应Bit0~Bit15，含义同 SetAxleSuckerFunc
	* @return 错误码
	*/
	errno_t GetAxleSuckerFunc(int id, std::vector<int>& func);

	/**
	* @brief 设置末端吸盘控制参数
	* @param [in] id 站号
	* @param [in] channel 通道使能，长度4：channel[0]=1-使能，0-不使能（下标0-3对应通道1-通道4）
	* @param [in] minPress 最小真空度，长度4
	* @param [in] maxPress 最大真空度（吸盘错误码），长度4
	* @param [in] time 超时时间(ms)
	* @return 错误码
	*/
	errno_t SetAxleSuckerCtrl(int id, const std::vector<int>& channel, const std::vector<int>& minPress, const std::vector<int>& maxPress, int time);

	/**
	* @brief 激活/复位吸盘
	* @param [in] id 站号
	* @param [in] act 1-激活；0-复位
	* @return 错误码
	*/
	errno_t SetAxleSuckerAct(int id, int act);

	/**
	* @brief 获取末端吸盘状态
	* @param [in] channel 吸盘通道；0-3（对应通道1-通道4）
	* @param [out] enable 激活状态
	* @param [out] done 吸附完成状态
	* @param [out] vacuumValue 真空度
	* @param [out] error 吸盘错误码
	* @return 错误码
	*/
	errno_t GetAxleSuckerState(int channel, int& enable, int& done, int& vacuumValue, int& error);

	/**
	* @brief 等待末端吸盘吸附完成信号
	* @param [in] channel 吸盘通道；0-3（对应通道1-通道4）
	* @param [in] timeout 超时时间(ms)，-1 表示永远等待
	* @param [in] state 状态：0-未吸附物体；1-吸附物体；2-物体脱落
	* @param [in] strategy 超时策略：0-报错停止；1-继续运行
	* @return 错误码
	*/
	errno_t WaitAxleSuckerState(int channel, int timeout, int state, int strategy);

	/**
	* @brief 获取末端LUA末端设备启用类型（含末端吸盘）
	* @param [out] forceSensorEnable 力传感器启用状态，0-不启用；1-启用
	* @param [out] gripperEnable 夹爪启用状态，0-不启用；1-启用
	* @param [out] IOEnable IO设备启用状态，0-不启用；1-启用
	* @param [out] dexhandEnable 灵巧手设备启用状态，0-不启用；1-启用
	* @param [out] suckerEnable 末端吸盘设备启用状态，0-不启用；1-启用
	* @return 错误码
	*/
	errno_t GetAxleLuaEnableDeviceType(int& forceSensorEnable, int& gripperEnable, int& IOEnable, int& dexhandEnable, int& suckerEnable);

	/**
	* @brief 获取当前配置的末端设备（含末端吸盘）
	* @param [out] forceSensorEnable 力传感器启用设备编号 0-未启用；1-启用
	* @param [out] gripperEnable 夹爪启用设备编号，0-不启用；1-启用
	* @param [out] IODeviceEnable IO设备启用设备编号，0-不启用；1-启用
	* @param [out] decHandEnable 灵巧手启用设备编号，0-不启用；1-启用
	* @param [out] suckerEnable 末端吸盘启用设备编号，0-不启用；1-启用（逗号串第40~47项）
	* @return 错误码
	*/
	errno_t GetAxleLuaEnableDevice(std::vector<int>& forceSensorEnable, std::vector<int>& gripperEnable, std::vector<int>& IODeviceEnable, std::vector<int>& decHandEnable, std::vector<int>& suckerEnable);

	/**
	 * @brief 设置打磨工具使能状态
	 * @param [in] state 0-不使能；1-使能
	 * @return 错误码
	 */
	errno_t PolishingDeviceEnable(int state);

	/**
	 * @brief 清除打磨工具错误
	 * @return 错误码
	 */
	errno_t PolishingClearError();

	/**
	 * @brief 打磨工具力矩传感器清零
	 * @return 错误码
	 */
	errno_t PolishingTorqueSensorReset();

	/**
	 * @brief 设置目标速度
	 * @param [in] vel 目标速度值（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetTargetVelocity(int vel);

	/**
	 * @brief 设置目标打磨接触力
	 * @param [in] torque 目标打磨接触力（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetTargetTorque(int torque);

	/**
	 * @brief 设置目标伸出距离
	 * @param [in] pos 目标位置（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetTargetPosition(int pos);

	/**
	 * @brief 设置控制模式
	 * @param [in] mode 控制模式（透传，数值含义由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetOperationMode(int mode);

	/**
	 * @brief 打磨头设置目标接触力
	 * @param [in] value 目标接触力（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetTargetTouchForce(int value);

	/**
	 * @brief 打磨头设置接触力至设定力过渡时间
	 * @param [in] value 时间（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetTargetTouchTime(int value);

	/**
	 * @brief 打磨头设置工件质量
	 * @param [in] value 工件质量（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t PolishingSetWorkPieceWeight(int value);

	/**
	 * @brief 设置当前打磨头类型
	 * @param [in] polishType 打磨头类型 101-赛威德；102-大儒DFC；103-舒能EFC；104-法奥EFC-200
	 * @return 错误码
	 */
	errno_t SetPolishType(int polishType);

	/**
	 * @brief 打磨头设置位置限制
	 * @param [in] minPos 最小位置限制（透传，单位由打磨头决定）
	 * @param [in] maxPos 最大位置限制（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t SetPolishPosLimit(int minPos, int maxPos);

	/**
	 * @brief 打磨头设置速度限制
	 * @param [in] velLmt 速度限制（透传，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t SetPolishVelLimit(int velLmt);

	/**
	 * @brief 获取打磨头实时状态反馈
	 * @param [out] polishType 当前生效类型 101-赛威德 102-大儒DFC 103-舒能EFC 104-法奥EFC-200
	 * @param [out] errorCode 打磨头错误码 0-无错误 其他-打磨头错误码
	 * @param [out] actualTorque 当前反馈的打磨力矩（int16，单位由打磨头决定）
	 * @param [out] actualPos 当前反馈的打磨位置（double，单位由打磨头决定）
	 * @return 错误码
	 */
	errno_t GetPolishingState(int& polishType, int& errorCode, int& actualTorque, double& actualPos);


	/**
	 *@brief  机器人接口类析构函数
	 */
	~FRRobot();

private:
	void RobotInstCmdSendRoutineThread();
	void RobotInstCmdRecvRoutineThread();
	void RobotTaskRoutineThread();
	char serverUrl[64];

	bool rpc_done = false;

	/**
	 * @brief 下载文件
	 * @param [in] fileType 文件类型    0-lua文件
	 * @param [in] fileName 文件名称    “test.lua”
	 * @param [in] saveFilePath 保存文件路径    “C：//test/”
	 * @return 错误码
	 */
	errno_t FileDownLoad(int fileType, std::string fileName, std::string saveFilePath);

	/**
	 * @brief 上传文件
	 * @param [in] fileType 文件类型    0-lua文件
	 * @param [in] fileName 文件名称    “test.lua”
	 * @param [in] upLoadFilePath 保存文件路径    “C：//test/”
	 * @return 错误码
	 */
	errno_t FileUpLoad(int fileType, std::string filePath, int reUp = 0);

	errno_t GetFileUploadBreakState(int& breakFlag, std::string& md5, int& fileSize, int& curSentSize);

	/**
	 * @brief 上传文件
	 * @param [in] fileType 文件类型    0-lua文件
	 * @param [in] fileName 文件名称    “test.lua”
	 * @return 错误码
	 */
	errno_t FileDelete(int fileType, std::string fileName);

	/* 根据字符分割字符串 */
	std::vector<std::string> split(const std::string& s, char delim);

	/* 根据字符串分割字符串 */
	std::vector<std::string> split(std::string s, std::string delimiter);

	//判断当前通信是否正常  正常返回false，异常反馈true
	bool IsSockError();

	//判断当前安全状态，安全停止、主子故障等
	int GetSafetyCode();

private:
	uint8_t robot_instcmd_send_exit = 0;
	uint8_t robot_instcmd_recv_exit = 0;
	uint8_t robot_task_exit = 0;
	bool is_sendcmd = false;
	char g_sendbuf[1024 * 4] = { 0 };
	char g_recvbuf[1024 * 4] = { 0 };
	int g_sock_com_err;
	double fileUploadPercent;
	int robotProgramErrLinNum = 0;
	int robotProgramErrCode = 0;
	uint8_t cmdFrameCnt = 0;

	char robot_ip[64];
	std::shared_ptr<ROBOT_STATE_PKG> robot_state_pkg;
	std::shared_ptr <FRCNDEClient> cndeClient;
	std::shared_ptr<FRTCPClientBase> cmdClient;
	std::shared_ptr<FRUDPClientBase> udpCmdClient;

	std::shared_ptr<std::mutex> robotStateMutex;

	bool TLSEnable = false;
};

#endif
