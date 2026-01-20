#!/usr/bin/env python3
import hal
import time
import asyncio
from asyncua import Server, ua

# -----------------------------
# 配置参数
# -----------------------------
JOINT_COUNT = 12  # 监控 Joint 0 到 11
JOINT_OO = 12
JOINT_AY = 36
JOINT_BY = 37
EXTRA_JOINTS = [JOINT_OO, JOINT_AY, JOINT_BY]
indices = list(range(JOINT_COUNT)) + EXTRA_JOINTS
OPCUA_ENDPOINT = "opc.tcp://0.0.0.0:4840/freeopcua/server/"
NAMESPACE_URI = "http://linuxcnc.joint.monitor"

async def main():
    # 1. 初始化 LinuxCNC HAL 组件
    h = hal.component("joint_opcua_gateway")
    h.ready()

    # 2. 初始化 OPC UA 服务器
    server = Server()
    await server.init()
    server.set_endpoint(OPCUA_ENDPOINT)
    server.set_server_name("LinuxCNC OPCUA Server")

    idx = await server.register_namespace(NAMESPACE_URI)

    # 3. 动态创建节点结构
    node_obj = await server.nodes.objects.add_object(idx, "LinuxCNCMachine")
    
    # 使用字典存储节点，key 为关节索引，value 为对应的 OPC UA 变量对象
    joint_nodes = {}
    
    for i in indices:
        # 在 Machine 对象下为每个关节创建一个变量
        # 节点名称如: Joint0_Posfb, Joint1_Posfb ...
        var_name = f"Joint{i}_Posfb"
        # node = await node_obj.add_variable(idx, var_name, 0.0)
        # 改成float
        node = await node_obj.add_variable(idx, var_name, 0.0, varianttype=ua.VariantType.Float)
        await node.set_writable(False) # 传感器反馈值设为只读
        joint_nodes[i] = node

    print(f"OPC UA Server started with {JOINT_COUNT} joints.")
    print(f"Monitoring joint.0~5.pos-fb... Press Ctrl+C to stop.")

    # 4. 启动服务器上下文并进入循环
    async with server:
        try:
            while True:
                # 批量更新所有关节数据
                for i in indices:
                    # 构造 Pin 名称
                    active_pin = f"joint.{i}.active"
                    pos_fb_pin = f"joint.{i}.pos-cmd"
                    
                    # 只有当该轴处于 active 状态时才尝试读取
                    if hal.get_value(active_pin):
                        val = float(hal.get_value(pos_fb_pin))
                        # 对 36、37 号轴做单位放大
                        if i in (36, 37):
                            val *= 1000.0
                        # 更新对应的 OPC UA 节点
                        await joint_nodes[i].write_value(ua.Variant(val, ua.VariantType.Float))
                
                # 打印第一个关节作为心跳参考（可选）
                # 

                # 采样周期 1ms
                await asyncio.sleep(0.001)
        except KeyboardInterrupt:
            print("\nShutting down...")
        except Exception as e:
            print(f"Error: {e}")
        finally:
            h.exit()
            print("HAL component exited.")

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass

