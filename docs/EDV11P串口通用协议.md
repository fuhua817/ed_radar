# EDV11P串口通用协议

修订记录

| **序号** | **版本** | **变更说明** | **日期** | **作者** |
| --- | --- | --- | --- | --- |
| 1 | V1.0 | 创建文档用于人数统计/轨迹跟踪 | 2026/3/19 | 王哲文 |
| 2 | V1.1 | 增加-跌倒状态上报 和 人存超时 | 2026/4/13 | 严哲峰 |
| 3 | V1.2 | 增加：跌倒debug设置命令<br>删除：人存时延设置 | 2026/4/20 | 严哲峰 |
| 4 | v1.3 | 添加感应区和屏蔽区设置 | 2026/4/23 | 王哲文 |
| 5 | V1.4 | 1 增加运动灵敏度和存在灵敏度设置<br>2 修改debug设置命令type值 | 2026/4/24 | 严哲峰 |
| 6 | V1.5 | 1 增加工作模式 4 ，用于自动测量安装高度 | 2026/4/27 | 严哲峰 |
| 7 | V1.6 | 1 删除跌倒debug命令 | 2026/4/30 | 严哲峰 |
| 8 | V1.7 | 1.  增加自学习相关功能<br>    <br>2.  增加关闭雷达射频模式<br>    <br>3.  增加关闭存在功能 | 2026/5/19 | 王哲文 |
| 9 | V1.8 | 1 区分跌倒和人数统计各自支持的命令<br>2 跌倒增加Tx功率配置 | 2026/6/9 | 严哲峰 |
| 10 | V1.9 | 1 增加面向松下需求的跌倒目标坐标报告0x73 | 2026/7/14 | 严哲峰 |

# 串口通信约定

*   波特率：921600(默认)
    
*   数据位：8
    
*   奇偶校验：无
    
*   停止位：1
    
*   数据流控：无
    
*   如无特殊说明，本协议默认使用大端模式
    

注意：目前版本为非正式版，后续更新可能与此版本协议并不兼容

# 帧格式

版本号和厂商ID单独制定命令握手，op修改为操作符，数据区采用TLV

| 字段 | 字节 | 字节数 | 说明 |
| --- | --- | --- | --- |
| 帧头 | BYTE1 | 2 | 固定为0x45 0x44 |
|  | BYTE2 |
| 长度 | BYTE3 | 2 | 整包数据的长度 |
|  | BYTE4 |
| msg id | BYTE5 | 2 | 传输数据序列号，范围 0~0xfff0，到达 0xfff0 之后重新回到 0 |
|  | BYTE6 |
| op | BYTE7 | 1 | 操作类型 |
| type | BYTE8 | 1 | TLV数据格式type+length+Value |
| length | BYTE9 | 2 |
|  | BYTE10 |
| value | BYTEN | N |
| 校验码 | BYTE10+N | 1 | 从帧头开始，按字节求和，得出的结果对 256 求余 |

**操作类型说明**

| **操作类型** | **op** | **备注** |
| --- | --- | --- |
| Get | 0xA0 | 参数获取 |
| Set | 0xA1 | 参数设置 |
| Report | 0xA2 | 被动状态上报，对Get、Set回复 |
| Status | 0xA3 | 主动状态上报 |
| 透传 | 0xA4 | 预留 |
| ACK | 0xA9 | ack回复 |

**类型说明** 

| **命令** | **type** | **数据长度** | **允许操作** | **取值范围** | **备注** |
| --- | --- | --- | --- | --- | --- |
| **通用功能** |  |  |  |  |  |
| 产品信息 | 0x01 | 3Byte | Get/Report | \- | 1BYTE：协议版本<br>默认：0<br>2-3BYTE：厂商ID<br>默认："ED" |
| 雷达模块信息 | 0x02 | 16Byte | Get/Report | \- | 1-9BYTE：设备ID<br>默认："EDV11P\_VB"<br>10BYTE：","<br>11-16BYTE：固件版本<br>默认："V0.0.0"<br>17BYTE：","<br>18-23BYTE：软件ID<br>默认：“0xFFFF” |
| 工作模式 | 0x05 | 1Byte | Get/Set/Report | 0-3 | 0：调试模式<br>1：追踪/人数统计模式<br>2：体征检测模式<br>3：跌倒检测模式<br>4:   自适应学习模式，目前能自动学习安装高度，学习完成后会自动切换回模式3（仅跌倒产品支持）<br>5： 关闭雷达射频<br>默认：1 |
| 设置上报频率 | 0x10 | 2Byte | Get/Set/Report | 0-65535 | 主动上报信息的间隔时间，单位：50ms，设置为0时不上报 |
| **人数统计/目标追踪/跌倒** |  |  |  |  |  |
| 检测范围 | 0x20 | 8Byte | Get/Set/Report | \-500-500 | 1-2Byte：检测范围的x坐标最小值，格式：int16<br>单位：cm，默认：-300<br>3-4Byte：检测范围的x坐标最大值，格式：int16<br>单位：cm，默认：300<br>5-6Byte：检测范围的y坐标最小值，格式：int16，单位：cm<br>单位：cm，默认：-300<br>7-8Byte：检测范围的y坐标最大值，格式：int16<br>单位：cm，默认：300 |
| 检测高度 | 0x21 | 4Byte | Get/Set/Report | 0-400 | 1-2Byte：检测的最小高度，<br>格式：uint16<br>单位：cm，默认：50<br>3-4Byte：检测的最大高度<br>格式：uint16<br>单位：cm，默认：250 |
| 挂高 | 0x22 | 2Byte | Get/Set/Report | 0-400 | 实际的挂高高度<br>格式：uint16<br>单位：cm，默认：300 |
| 运动灵敏度 | 0x23 | 1Byte | Get/Set/Report | 0~10 | 数值越大运动触发效果越灵敏 |
| 存在灵敏度 | 0x24 | 1Byte | Get/Set/Report | 0~10 | 数值越大存在保持效果越灵敏 |
| 感应区数量<br>（仅人数统计产品支持） | 0x25 | 1Byte | Get/Set/Report | 1~10 | 打开的感应区数量，默认：1 |
| 感应区设置<br>（仅人数统计产品支持） | 0x26 | nByte | Get/Set/Report | 编号：<br>1~10<br>感应区xy：<br>\-500~500<br>感应区高度：0~500 | （仅人数统计产品支持）<br>1Byte：感应区a编号<br>2-3Byte：感应区a的x坐标最小值，格式：int16，单位：cm<br>4-5Byte：感应区a的x坐标最大值，格式：int16，单位：cm<br>6-7Byte：感应区a的y坐标最小值，格式：int16，单位：cm<br>8-9Byte：感应区a的y坐标最大值，格式：int16，单位：cm<br>10-11Byte：感应区a最小高度<br>格式：uint16，单位：cm<br>12-13Byte：感应区a最大高度<br>格式：uint16，单位：cm<br>14Byte：感应区b编号<br>15-16Byte：感应区b的x坐标最小值，格式：int16，单位：cm<br>17-18Byte：感应区b的x坐标最大值，格式：int16，单位：cm<br>19-20Byte：感应区b的y坐标最小值，格式：int16，单位：cm<br>21-22Byte：感应区b的y坐标最大值，格式：int16，单位：cm<br>23-24Byte：感应区b最小高度<br>格式：uint16，单位：cm<br>25-26Byte：感应区b最大高度<br>格式：uint16，单位：cm<br>......<br>...... |
| 屏蔽区数量<br>（仅人数统计产品支持） | 0x27 | 1Byte | Get/Set/Report | 0~10 | 打开的屏蔽区数量，默认：0 |
| 屏蔽区设置<br>（仅人数统计产品支持） | 0x28 | nByte | Get/Set/Report | 编号：<br>1~10<br>屏蔽区xy：<br>\-500~500<br>屏蔽区高度：0-500 | 1Byte：屏蔽区a编号<br>2-3Byte：屏蔽区a的x坐标最小值，格式：int16，单位：cm<br>4-5Byte：屏蔽区a的x坐标最大值，格式：int16，单位：cm<br>6-7Byte：屏蔽区a的y坐标最小值，格式：int16，单位：cm<br>8-9Byte：屏蔽区a的y坐标最大值，格式：int16，单位：cm<br>10-11Byte：屏蔽区a最小高度<br>格式：uint16，单位：cm<br>12-13Byte：屏蔽区a最大高度<br>格式：uint16，单位：cm<br>14Byte：屏蔽区b编号<br>15-16Byte：屏蔽区b的x坐标最小值，格式：int16，单位：cm<br>17-18Byte：屏蔽区b的x坐标最大值，格式：int16，单位：cm<br>19-20Byte：屏蔽区b的y坐标最小值，格式：int16，单位：cm<br>21-22Byte：屏蔽区b的y坐标最大值，格式：int16，单位：cm<br>23-24Byte：屏蔽区b最小高度<br>格式：uint16，单位：cm<br>25-26Byte：屏蔽区b最大高度<br>格式：uint16，单位：cm<br>......<br>...... |
| 目标消失延时 | 0x29 | 2Byte | Get/Set/Report | 2-65535 | 目标消失的延时时间<br>格式：uint16，单位：s |
| 存在开关<br>（仅人数统计产品支持） | 0x2A | 1Byte | Get/Set/Report | 0-1 | 0：关闭存在<br>1：打开存在 |
| 出厂设置状态 | 0x2F | 1Byte | Get/Set/Report | 0-1 | 0：非出厂设置状态<br>1：出厂设置状态<br>配置成1时即恢复出厂设置 |
| 进入自学习<br>（仅人数统计产品支持） | 0x30 | 2Byte | Set/Report | 30-65535 | 进入自学习，value为自学习时长<br>格式：uint16，单位：s |
| 退出自学习<br>（仅人数统计产品支持） | 0x31 | 1Byte | Set/Report | 1-2 | 1：退出自学习并保存参数<br>2：退出自学习并恢复参数 |
| 恢复自学习前参数<br>（仅人数统计产品支持） | 0x32 | 1Byte | Set/Report | 1 | 恢复自学习前参数 |
| 查询自学习状态<br>（仅人数统计产品支持） | 0x33 | 2Byte | Get/Report | 0-65535 | 查询剩余自学习时间<br>格式：uint16，单位：s |
| 追踪/人数目标上报<br>（仅人数统计产品支持） | 0x70 | nByte | status | \- | **感应区1：**<br>1Byte：感应区编号<br>2Byte：目标数量<br>**目标1：**<br>3Byte：目标ID<br>4-5Byte：目标x坐标，<br>格式：int16，单位：cm<br>6-7Byte：目标y坐标，<br>格式：int16，单位：cm<br>8-9Byte：目标z坐标，<br>格式：int16，单位：cm<br>**目标2：**<br>10Byte：目标ID<br>11-12Byte：目标x坐标，<br>格式：int16，单位：cm<br>13-14Byte：目标y坐标，<br>格式：int16，单位：cm<br>15-16Byte：目标z坐标，<br>格式：int16，单位：cm<br>**目标3：**<br>**......**<br>**......**<br>**感应区2：**<br>nByte：感应区编号<br>n+1Byte：目标数量<br>**目标1：**<br>**目标2：**<br>**......**<br>**......** |
| 跌倒&人存 |  |  |  |  |  |
| 设置Tx能量<br>（仅跌倒产品支持） | 0x40 | 1Byte | Set/Get/Report | 1~4 | 1-12dbm 2-14dbm，3-15dbm， 4-16db(默认) |
| 跌倒上报<br>（仅跌倒产品支持） | 0x72 | 2Byte | status |  | 1 Byte:有人 1<br>           无人 0<br>2 Byte: 跌倒状态 :0~2<br>0-无事件\正常<br>1-疑似跌倒<br>2-确认跌倒 |
| 跌倒目标上报(仅支持跌倒-松下版本产品) | 0x73 | nByte | status |  | 1 Byte: 目标总数<br>**目标1**<br>2 Byte: 目标ID<br>3 Byte：目标状态 0-正常；1-疑似跌倒；2-确认跌倒；<br>4-5Byte：目标x坐标，<br>格式：int16，单位：cm<br>6-7 Byte：目标y坐标，<br>格式：int16，单位：cm<br>**目标2：**<br>... |
| **OTA** |  |  |  |  |  |
| 从机版本 | 0x80 | 2Byte | Get/Report | - | 从机的软件ID<br>默认：0xFFFF |
| 同步MTU | 0x81 | 2Byte | Set/Report | 0-512 | 串口可支持的最大传输字节数，双方协商确认，以最小的为准 |
| OTA通知 | 0x82 | 10Byte | Set/Report | - | 开始OTA的通知，value为固件信息<br>1-2Byte：软件ID<br>3-6Byte：固件长度<br>格式：uint32<br>7-10Byte：固件crc32<br>格式：uint32 |
| OTA固件内容请求 | 0x83 | 4+MTUByte | Get/Report | - | 由从机向主机发起的固件请求指令<br>1-4Byte：数据包的偏移量<br>5-(4+MTU)Byte：数据包<br>大小：MTU |
| OTA升级结果上报 | 0x84 | 1+N | Status | 0-1 | 升级结果：<br>0x00：升级失败<br>0x01：升级成功 |

# 串口通信模式说明

## 命令字

**Get/Set**命令下发采用异步模式，接收方使用**Report**进行回复。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/vBPlNkr9J1ZPndG8/img/87c90652-57ea-4e71-be95-252025b1c1c1.png)

## 从机上报状态

从机 状态上报采用异步模式。从机 状态上报分为被动上报和主动上报两种情况。

*   **被动上报**：模组端发送**Get/Set**数据命令至 从机，从机 执行后使用**Report**返回状态。
    

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/YdgOk2bJB0PRgq4B/img/20e37e49-56d9-4bcc-96c4-2f603a16bdab.png)

*   **主动上报**：从机状态发生改变（例如目标出现/消失）时，将使用**Status**主动上报当前状态至模组。
    

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/YdgOk2bJB0PRgq4B/img/9f736347-5561-4f75-bd17-77e361d5afcd.png)

# OTA流程说明

OTA实现流程如下图：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/pkv9LjEm5iGDP9qb/bfb581fb81dd43539d312f7a4df65c322029.png)

# 命令举例

## 通用功能

| 读取产品信息 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0B | 0x00 01 | 0xA0 | 0x01 | 0x00 00 | \- | 0x3A |
| 设备响应 | 0x45 44 | 0x00 0E | 0x00 01 | 0xA2 | 0x01 | 0x00 03 | 0x00 45 44 | 0xC7 |

读取协议版本为0，厂商ID为“ED”

| 读取雷达模块信息 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0B | 0x00 01 | 0xA0 | 0x02 | 0x00 00 | \- | 0x3B |
| 设备响应 | 0x45 44 | 0x00 22 | 0x00 01 | 0xA2 | 0x02 | 0x00 17 | value | 0x4A |
| Value |  |  | 字节数 |  |  |  | 说明 |  |  |  |
| 0x45 44 56 31 31 50 5F 56 42 |  |  | 9 |  |  |  | 设备ID：<br>“EDV11P\_VB” |  |  |  |
| 0x2C |  |  | 1 |  |  |  | "," |  |
| 0x56 30 2E 30 2E 31 |  |  | 6 |  |  |  | 固件版本：<br>“V0.0.1” |  |  |  |
| 0x2C |  |  | 1 |  |  |  | "," |  |
| 0x30 78 46 46 46 46 |  |  | 6 |  |  |  | 软件ID：<br>“0xFFFF” |  |  |  |

| 设置工作模式为人数统计/目标追踪 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA1 | 0x05 | 0x00 01 | 0x01 | 0x3E |
| 设备响应 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA2 | 0x05 | 0x00 01 | 0x01 | 0x3F |

| 设置上报间隔为100ms |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA1 | 0x10 | 0x00 02 | 0x00 02 | 0x4C |
| 设备响应 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA2 | 0x10 | 0x00 02 | 0x00 02 | 0x4D |

## 人数统计/追踪功能

| 查询感应距离 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0B | 0x00 01 | 0xA0 | 0x20 | 0x00 00 | \- | 0x55 |
| 设备响应 | 0x45 44 | 0x00 13 | 0x00 01 | 0xA2 | 0x20 | 0x00 08 | range | 0x65 |
| range |  |  | 字节数 |  |  |  | 说明 |  |
| 0xFE D4 |  |  | 2 |  |  |  | 最小x坐标，-300cm |  |
| 0x01 2C |  |  | 2 |  |  |  | 最大x坐标，300cm |  |
| 0xFE D4 |  |  | 2 |  |  |  | 最小y坐标，-300cm |  |
| 0x01 2C |  |  | 2 |  |  |  | 最大y坐标，300cm |  |

| 设置检测高度 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0F | 0x00 01 | 0xA1 | 0x21 | 0x00 04 | height | 0x8B |
| 设备响应 | 0x45 44 | 0x00 0F | 0x00 01 | 0xA2 | 0x21 | 0x00 04 | height | 0x8C |
| range |  |  | 字节数 |  |  |  | 说明 |  |
| 0x00 32 |  |  | 2 |  |  |  | 最小高度，50cm |  |
| 0x00 FA |  |  | 2 |  |  |  | 最大高度，250cm |  |

| 设置挂高高度为300cm |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA1 | 0x22 | 0x00 02 | 0x01 2C | 0x89 |
| 设备响应 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA2 | 0x22 | 0x00 02 | 0x01 2C | 0x8A |

| 设置运动灵敏度 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA1 | 0x23 | 0x00 01 | 0x00 | 0x5B |
| 设备响应 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA2 | 0x23 | 0x00 01 | 0x00 | 0x5C |

| 设置存在灵敏度 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA1 | 0x24 | 0x00 01 | 0x00 | 0x5C |
| 设备响应 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA2 | 0x24 | 0x00 01 | 0x00 | 0x5D |

| 主动上报当前目标 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 模块发送 | 0x45 44 | 0x00 32 | 0x00 31 | 0xA3 | 0x70 | 0x00 27 | targets | 0x60 |
| targets |  |  | 字节数 |  |  |  | 说明 |  |
| 0x01 |  |  | 1 |  |  |  | 感应区编号1 |  |
| 0x04 |  |  | 1 |  |  |  | 感应区1一共有4个目标 |  |
| 0x02 |  |  | 1 |  |  |  | 目标ID为2 |  |
| 0x FF 88 00 6F 00 95 |  |  | 6 |  |  |  | 目标x坐标为：-120cm<br>目标y坐标为：111cm<br>目标z坐标为：149cm |  |
| 0x03 |  |  | 1 |  |  |  | 目标ID为3 |  |
| 0xFF E4 00 26 00 CB |  |  | 6 |  |  |  | 目标x坐标为：-28cm<br>目标y坐标为：38cm<br>目标z坐标为：203cm |  |
| 0x04 |  |  | 1 |  |  |  | 目标ID为4 |  |
| 0x00 24 FF 48 00 C7 |  |  | 6 |  |  |  | 目标x坐标为：36cm<br>目标y坐标为：-184cm<br>目标z坐标为：199cm |  |
| 0x02 |  |  | 1 |  |  |  | 感应区编号2 |  |
| 0x02 |  |  | 1 |  |  |  | 感应区2一共有2个目标 |  |
| 0x05 |  |  | 1 |  |  |  | 目标ID为5 |  |
| 0xFF F0 00 5E 00 B0 |  |  | 6 |  |  |  | 目标x坐标为：-16cm<br>目标y坐标为：94cm<br>目标z坐标为：176cm |  |
| 0x06 |  |  | 1 |  |  |  | 目标ID为6 |  |
| 0xFF 75 FF 4A 00 D3 |  |  | 6 |  |  |  | 目标x坐标为：-139cm<br>目标y坐标为：-182cm<br>目标z坐标为：211 |  |

| 主动上报当前跌倒情况 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 模块发送 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA3 | 0x72 | 0x00 02 | 0x00 00 | 0xAE |

## OTA功能

| 查询从机版本 |  |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op |  | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 |  | BYTE8 | BYTE9-BYTE 10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0B | 0x00 01 | 0xA0 |  | 0x80 | 0x00 00 | \- | 0xB5 |
| 设备响应 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA2 |  | 0x80 | 0x00 02 | 0xFF FF | 0XAB |

从机软件ID为0xFFFF

| 同步MTU |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA1 | 0x81 | 0x00 02 | 0x0100 | 0xBC |
| 设备响应 | 0x45 44 | 0x00 0D | 0x00 01 | 0xA2 | 0x81 | 0x00 02 | 0x0200 | 0xBE |

主机MTU为 256，从机MTU为512，选取较小的256作为MUT

| 上层通知从机开始升级 |  |  |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 |  | msg id | op | type |  | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 |  | BYTE5-BYTE6 | BYTE7 | BYTE8 |  | BYTE9- BYTE10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 15 |  | 0x00 01 | 0xA1 | 0x82 |  | 0x00 0A | value | 0x9F |
| 设备响应 | 0x45 44 | 0x00 0C |  | 0x00 01 | 0xA2 | 0x82 |  | 0x00 01 | 0x01 | 0xBC |
| Value |  |  | 字节数 |  |  |  | 说明 |  |  |  |
| 0xFA AF |  |  | 2 |  |  |  | 升级固件版本号为0xFAAF |  |  |  |
| 0x00 00 20 00 |  |  | 4 |  |  |  | 固件大小为8192字节 |  |  |  |
| 0x01 02 03 04 |  |  | 4 |  |  |  | 固件CRC32为0x01020304 |  |  |  |

| 从机请求升级固件包 |  |  |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 |  | msg id | op | type |  | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 |  | BYTE5-BYTE6 | BYTE7 | BYTE8 |  | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0F |  | 0x00 01 | 0xA0 | 0x83 |  | 0x00 04 | packet offset | 0xC0 |
| 设备响应 | 0x45 44 | 0xXX XX |  | 0x00 01 | 0xA2 | 0x83 |  | 0xXXXX | data | 0xXX |
| packet offset |  |  | 字节数 |  |  |  | 说明 |  |  |  |
| 0x 00 00 00 00 |  |  | 4 |  |  |  | 数据包的偏移量为0x00 00 00 00（固件的位置） |  |  |  |
| data |  |  | 字节数 |  |  |  | 说明 |  |  |  |
| ... ... |  |  | MTU |  |  |  | 数据包的大小 |  |  |  |

| 从机上报升级结果 |  |  |  |  |  |  |  |  |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 格式 | 帧头 | 长度 | msg id | op | type | length | Value | 校验和 |
| 字节 | BYTE1-BYTE2 | BYTE3-BYTE4 | BYTE5-BYTE6 | BYTE7 | BYTE8 | BYTE9-10 | BYTE N | BYTE11+N |
| 主机发送 | 0x45 44 | 0x00 0C | 0x00 01 | 0xA3 | 0x84 | 0x00 01 | 0x01 | 0xBF |

从机上报：OTA升级成功