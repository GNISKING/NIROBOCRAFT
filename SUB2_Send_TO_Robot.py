#def pixel_to_robot(px, py):
#    scale_x = -0.000500
#    scale_y = -0.000700#498
#
#    px0, py0 = 425, 222
#    rx0, ry0 = -0.1825, -0.4032
#
#
#    rx = rx0 + (py -py0) * scale_x
#    ry = ry0 + (px - px0) * scale_y
#    return rx, ry 



#def pixel_to_robot(px, py):
#
#    base_pixel = (60,95)
#    base_robot = (-0.04773,-0.42269)
#
#
#    scale_x = -0.0011389
#    scale_y = -0.0011776#498
#
#    px0, py0 = 73, 354 # -0.3294 -0.1680 //427,354 -0.3258  -0.3416
#    rx0, ry0 = -0.3294, -0.1680
#
#
#    rx = rx0 + (py -py0) * scale_x
#    ry = ry0 + (px-px0)  * scale_y
#    return rx, ry

def pixel_to_robot(px, py):
    # 실험값 기반으로 스케일 설정
    scale_x = -0.000500  # 픽셀 x → 로봇 X (가로) #952
    scale_y = -0.000495  # 픽셀 y → 로봇 Y (세로)

    # 기준 픽셀 (60, 95) 에서 기준 로봇 좌표
    px0, py0 = 386, 75
    rx0, ry0 = -0.18275, -0.35432

    # 변환
    rx = rx0 + (py - py0) * scale_x  # X좌표는 픽셀 x 기반
    ry = ry0 + (px - px0) * scale_y  # Y좌표는 픽셀 y 기반

    return rx, ry 



# px1 py1 = 404 114 // rx1 ry1 = -0.1666 -0.3808
# px2 py2 = 214 114 // -0.1666 -0.1935