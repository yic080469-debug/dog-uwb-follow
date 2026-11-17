import time
from common import read_yaml
import os
from base_path import cfg_dir
from event_detect_in_rtsp import eventDetectInRgb


def simple_detection_loop():
    """
    最简单的检测循环：只检测目标，不计算方位角
    """
    # 1. 加载配置
    config = read_yaml(os.path.join(cfg_dir, "M20.yaml"))
    alg_type = "unlicensedBusinessVendor"
    
    # 2. 创建检测器
    detector = eventDetectInRgb(config)
    
    print("开始持续检测目标...")
    print("=" * 50)
    
    attempt = 0
    while True:
        attempt += 1
        print(f"\n--- 第 {attempt} 次检测 ---")
        
        # 3. 直接调用检测方法（内部已轮询三个相机）
        result = detector.detect_target_with_ai_trig_det(alg_type)
        
        if result:
            # 解包结果：相机位置、边界框、浮点边界框、图像尺寸
            cam_pos, rect, rectFloat, size_wh = result
            
            print(f"✓ 检测成功！")
            print(f"  发现目标的相机: {cam_pos}")
            print(f"  目标位置: {rect}")
            
            # 返回结果，可以根据需要处理
            return {
                "success": True,
                "cam_pos": cam_pos,
                "rect": rect,
                "attempt": attempt
            }
        else:
            print(f"✗ 未检测到目标")
        
        # 等待一段时间再继续检测
        time.sleep(0.5)


if __name__ == "__main__":
    result = simple_detection_loop()
    if result["success"]:
        print(f"\n最终结果：在 {result['attempt']} 次尝试后，在相机 {result['cam_pos']} 中发现目标")