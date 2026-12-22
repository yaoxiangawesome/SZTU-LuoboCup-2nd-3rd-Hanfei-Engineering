############### Add include ###################
list(APPEND ADD_INCLUDE "")
list(APPEND ADD_PRIVATE_INCLUDE "")
###############################################

############ Add source files #################
# main/src 下包含 main.cpp、yolo_runner.*、uart_link.*、uart_frame.*、serial_port.*。
append_srcs_dir(ADD_SRCS "src")
###############################################

###### Add required/dependent components ######
# nn：YOLO11 推理；vision：相机/图像；peripheral：把 A19/A18 配成 UART1。
# 串口用 termios 直接读写 /dev/ttyS1，不依赖 OpenCV。
list(APPEND ADD_REQUIREMENTS basic vision nn peripheral)
###############################################

# 漏掉这一行，MaixCDK 不会把 main 注册成组件，configure 阶段会报
# "get main components requirements info ... failed: main not found"。
register_component()
