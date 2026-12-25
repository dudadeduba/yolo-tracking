import asyncio
from mavsdk_grpc import System

async def main():
    drone = System()

    # 改成你的实际 USB 设备地址
    await drone.connect(
        system_address="serial:///dev/ttyACM0"
    )

    print("正在连接 PX4...")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("PX4 连接成功")
            break

    async for mode in drone.telemetry.flight_mode():
        print("当前飞行模式:", mode)
        break

    async for health in drone.telemetry.health():
        print("本地位置有效:", health.is_local_position_ok)
        print("本地高度有效:", health.is_local_altitude_ok)
        break

    async for armed in drone.telemetry.armed():
        print("是否解锁:", armed)
        break

asyncio.run(main())
