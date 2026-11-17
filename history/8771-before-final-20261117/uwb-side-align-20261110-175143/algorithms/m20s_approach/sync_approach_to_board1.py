#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
M20S 目标逼近算法一键部署同步脚本 (用于板1: 10.21.33.206)
- 检查板1网络与SSH连通性
- 上传 py_script/M20/ 核心代码 (包含修复后的底盘运控驱动、心跳维持、Web调试台)
- 上传 config/M20.yaml
- 重启 m20s-approach Docker 容器
"""

import os
import sys
import time
import paramiko

REMOTE_HOST = "10.21.33.206"
REMOTE_PORT = 22
REMOTE_USER = "cat"
REMOTE_PASS = "temppwd"

REMOTE_CODE_DIR = "/opt/m20/m20s_approach/py_script/M20"
REMOTE_CFG_DIR = "/opt/m20/m20s_approach/config"

LOCAL_DIR = os.path.dirname(os.path.abspath(__file__))
LOCAL_CODE_DIR = os.path.join(LOCAL_DIR, "py_script", "M20")
LOCAL_CFG_DIR = os.path.join(LOCAL_DIR, "config")


def main():
    print(f"[*] 正在尝试连接边缘板1 ({REMOTE_HOST}:{REMOTE_PORT})...")
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())

    try:
        ssh.connect(REMOTE_HOST, port=REMOTE_PORT, username=REMOTE_USER, password=REMOTE_PASS, timeout=6)
        print("[+] SSH 连接成功！")
    except Exception as e:
        print(f"[-] 连接板1失败: {e}")
        print("    (提示: 若机器狗处于关机状态，请在机器狗开机通电后再运行此脚本)")
        return False

    sftp = ssh.open_sftp()

    # 1. 确保远端目标目录存在
    def mkdir_p(remote_path):
        dirs = []
        p = remote_path
        while len(p) > 1:
            dirs.append(p)
            p = os.path.dirname(p)
        for d in reversed(dirs):
            try:
                sftp.mkdir(d)
            except Exception:
                pass

    mkdir_p(REMOTE_CODE_DIR)
    mkdir_p(REMOTE_CFG_DIR)

    # 2. 上传 py_script/M20/
    print(f"[*] 正在同步代码目录: {LOCAL_CODE_DIR} -> {REMOTE_CODE_DIR}")
    for fname in os.listdir(LOCAL_CODE_DIR):
        if fname.endswith(".py"):
            lpath = os.path.join(LOCAL_CODE_DIR, fname)
            rpath = f"{REMOTE_CODE_DIR}/{fname}"
            print(f"  -> 上传 {fname}...")
            sftp.put(lpath, rpath)

    # 3. 上传 config/M20.yaml
    cfg_file = os.path.join(LOCAL_CFG_DIR, "M20.yaml")
    if os.path.exists(cfg_file):
        print(f"  -> 上传配置文件 M20.yaml...")
        sftp.put(cfg_file, f"{REMOTE_CFG_DIR}/M20.yaml")

    sftp.close()

    # 4. 重启 m20s-approach 容器
    print("[*] 正在重启 m20s-approach 容器以应用最新协议与控制驱动...")
    stdin, stdout, stderr = ssh.exec_command("docker restart m20s-approach")
    out = stdout.read().decode('utf-8').strip()
    err = stderr.read().decode('utf-8').strip()
    if err:
        print(f"[-] 重启警告/报错: {err}")
    else:
        print(f"[+] 容器重启成功: {out}")

    # 5. 检查容器状态
    time.sleep(2)
    stdin, stdout, stderr = ssh.exec_command("docker ps --filter name=m20s-approach --format 'table {{.Names}}\t{{.Status}}\t{{.Ports}}'")
    print(stdout.read().decode('utf-8'))

    ssh.close()
    print("[+] 全部同步与更新已顺利完成！")
    return True


if __name__ == '__main__':
    main()
