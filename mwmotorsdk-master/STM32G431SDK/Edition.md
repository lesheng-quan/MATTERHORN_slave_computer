# 版本记录
STM32G4SDK_DEMO_E1.2  
- 修改` MWHeartbeatRec`函数中`controllerErrorFlag`不是直接赋值而是获取bit0位的错误，添加其中的梯形轨迹完成标志位`trajectoryDoneFlag`.  
- 解决测试样例中`MWPosControl`函数缺少一个参数的问题。  
- 添加有关电机参数数据请求接收函数，更新了有关RxSdo的函数（与TxSdo函数功能进行合并）。  
- 将所有测试功能打包到MWTest.c中，增添写入ENDPOINT数据测试样例。依照本次修改更新 README.md.  
  
STM32G4SDK_DEMO_E1.1  
- 丰富了注释，更新上一版中 README.md 没有更新的测试样例描述  

STM32G4SDK_DEMO_E1.0  
- 初版SDK  

