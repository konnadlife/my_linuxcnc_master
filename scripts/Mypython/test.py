#!/usr/bin/env python3
import hal
import time
import asyncio
from asyncua import Server, ua

# -----------------------------
# 配置参数
# -----------------------------
JOINT_NUM = 0
PIN_POS_CMD = f"joint.{JOINT_NUM}.pos-cmd"
PIN_ACTIVE  = f"joint.{JOINT_NUM}.active"
PIN_VEL_CMD = f"joint.{JOINT_NUM}.vel-cmd"

OPCUA_ENDPOINT = "opc.tcp://0.0.0.0:4840/freeopcua/server/"
NAMESPACE_URI = "http://linuxcnc.joint.monitor"

async def main():
    # 1. 初始化 LinuxCNC HAL 组件
    # 在 Python 中，必须先创建 component 才能 get_value
    h = hal.component("joint_opcua_gateway")
    h.ready()

    # 2. 初始化 OPC UA 服务器
    server = Server()
    await server.init()
    server.set_endpoint(OPCUA_ENDPOINT)
    server.set_server_name("LinuxCNC OPCUA Server")

    # 注册命名空间
    idx = await server.register_namespace(NAMESPACE_URI)

    # 创建节点结构: Objects -> Machine -> Joint0 -> Position
    node_obj = await server.nodes.objects.add_object(idx, "LinuxCNCMachine")
    pos_node = await node_obj.add_variable(idx, "Joint0_PosCmd", 0.0)
    
    # 设置为只读（对于外部客户端而言），并确保数据类型为 Double
    await pos_node.set_writable(False) 

    print(f"OPC UA Server started at {OPCUA_ENDPOINT}")
    print(f"Monitoring {PIN_POS_CMD}... Press Ctrl+C to stop.")

    # 3. 启动服务器上下文并进入循环
    async with server:
        try:
            while True:
                # 读取 HAL 数据
                active = hal.get_value(PIN_ACTIVE)
                
                if active:
                    # 这里的逻辑：只要 active 就更新，或者你可以保留原有的速度判定逻辑
                    pos = hal.get_value(PIN_POS_CMD)
                    
                    # 更新 OPC UA 节点值
                    # 使用 ua.Variant 显式指定类型可以提高与其他仿真软件的兼容性
                    await pos_node.write_value(float(pos))
                    
                    # 打印调试（可选，高频运行时建议注释掉）
                    print(f"Updating: {pos:.6f}")

                # 采样周期：0.001s (1kHz) 左右
                # 注意：这是用户空间通信，受 Linux 调度影响，无法保证严格硬实时
                await asyncio.sleep(0.001)

        except KeyboardInterrupt:
            print("\nShutting down servers...")
        except Exception as e:
            print(f"An error occurred: {e}")
        finally:
            # 4. 资源清理
            h.exit()
            print("HAL component exited.")

if __name__ == "__main__":
    # 使用 asyncio 运行主异步函数
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass

