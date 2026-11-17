import os
import sys
import pathlib

scriptFile_absPath = pathlib.Path(__file__).resolve()#本代码脚本所在的绝对路径
scriptFile_absPath_up_1 = scriptFile_absPath.parents[0]#本代码脚本所在的父目录，绝对路径
scriptFile_absPath_up_2 = scriptFile_absPath.parents[1]#本代码脚本所在的祖父级目录，绝对路径
scriptFile_absPath_up_3 = scriptFile_absPath.parents[2]#本代码脚本所在的曾祖父级目录，绝对路径
# scriptFile_absPath_up_4 = scriptFile_absPath.parents[3]#本代码脚本所在的曾祖父的父级目录，绝对路径
# scriptFile_absPath_up_5 = scriptFile_absPath.parents[4]#本代码脚本所在的曾祖父的父级目录，绝对路径
# scriptFile_absPath_up_6 = scriptFile_absPath.parents[5]#本代码脚本所在的曾祖父的父级目录，绝对路径
# scriptFile_absPath_up_7 = scriptFile_absPath.parents[6]#本代码脚本所在的曾祖父的父级目录，绝对路径

scriptFile_absPath_up_1 = str(scriptFile_absPath_up_1)
scriptFile_absPath_up_2 = str(scriptFile_absPath_up_2)
scriptFile_absPath_up_3 = str(scriptFile_absPath_up_3)
# scriptFile_absPath_up_4 = str(scriptFile_absPath_up_4)
# scriptFile_absPath_up_5 = str(scriptFile_absPath_up_5)
# scriptFile_absPath_up_6 = str(scriptFile_absPath_up_6)
# scriptFile_absPath_up_7 = str(scriptFile_absPath_up_7)

#本代码脚本所在的父目录在当前终端路径中的相对路径
scriptFile_relatePath_2console = pathlib.Path(os.path.relpath(scriptFile_absPath, pathlib.Path.cwd()))
scriptFile_relatePath_2console = str(scriptFile_relatePath_2console)

# 数据和配置文件夹所在的目录
data_dir = os.path.join(scriptFile_absPath_up_3, "datas")
cfg_dir = os.path.join(scriptFile_absPath_up_3, "config")
lic_dir = os.path.join(scriptFile_absPath_up_3, "license")
log_dir = os.path.join(scriptFile_absPath_up_3, "logs")
# yolo_weights_dir = os.path.join(scriptFile_absPath_up_3, "yolo_weights")


# 脚本(src)所在的根目录
src_dir = scriptFile_absPath_up_1
if src_dir not in sys.path:
    sys.path.append(src_dir)

ROOT_DIR = scriptFile_absPath_up_3
if ROOT_DIR not in sys.path:
    sys.path.append(ROOT_DIR)


