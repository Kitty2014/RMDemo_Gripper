import sys
import os
import time
from typing import List, Tuple

# Add the parent directory of src to sys.path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))

from src.Robotic_Arm.rm_robot_interface import *


class RobotArmController:
    def __init__(self, ip, port, level=3, mode=2):
        """
        Initialize and connect to the robotic arm.

        Args:
            ip (str): IP address of the robot arm.
            port (int): Port number.
            level (int, optional): Connection level. Defaults to 3.
            mode (int, optional): Thread mode (0: single, 1: dual, 2: triple). Defaults to 2.
        """
        self.thread_mode = rm_thread_mode_e(mode)
        self.robot = RoboticArm(self.thread_mode)
        self.handle = self.robot.rm_create_robot_arm(ip, port, level)

        if self.handle.id == -1:
            print("\nFailed to connect to the robot arm\n")
            exit(1)
        else:
            print(f"\nSuccessfully connected to the robot arm: {self.handle.id}\n")

        # ---------------------------------------------------------------------
        # Modbus-RTU (末端接口板RS485) 相关参数
        # 图2里用的是“ModBus-RTU末端主站”，在 API 中对应：
        #   rm_set_modbus_mode(port=1, baudrate=115200, timeout=20)
        # 以及后续通过 rm_write_register(s) / rm_write_single_register 写寄存器。
        # ---------------------------------------------------------------------
        self._modbus_rtu_enabled: bool = False
        self._modbus_port: int = 1      # 1-末端接口板RS485接口为RTU主站
        self._modbus_device: int = 1    # 图2“目标设备 1”
        self._gripper_pos_addr: int = 258  # 图2 写 258 (2个寄存器)
        self._gripper_cmd_addr: int = 264  # 图2 写 264 (1个寄存器)

        # 强脑夹爪（示例截图）寄存器参数：起始地址 1010，连续写 6 个保持寄存器
        self._qiangnao_base_addr: int = 1010
        self._qiangnao_cmd_len: int = 6

    def disconnect(self):
        """
        Disconnect from the robot arm.

        Returns:
            None
        """

        # 如果启用了Modbus-RTU模式，建议在断开前关闭，恢复末端接口板默认通讯状态。
        if getattr(self, "_modbus_rtu_enabled", False):
            close_tag = self.robot.rm_close_modbus_mode(self._modbus_port)
            if close_tag != 0:
                print(
                    f"\n[WARN] rm_close_modbus_mode(port={self._modbus_port}) failed, code: {close_tag}\n")

        handle = self.robot.rm_delete_robot_arm()
        if handle == 0:
            print("\nSuccessfully disconnected from the robot arm\n")
        else:
            print("\nFailed to disconnect from the robot arm\n")

    # ---------------------------------------------------------------------
    # Modbus-RTU 夹爪控制（图2示例）
    # ---------------------------------------------------------------------
    @staticmethod
    def _int16_to_modbus_bytes(value: int, byteorder: str = "big") -> List[int]:
        """将 int16 / uint16 转成 Modbus 寄存器的2字节序列。

        rm_write_registers() 在 SDK 里要求传入 byte 数组（长度 = num * 2）。
        Modbus 常规字节序是“大端”：高字节在前。
        """
        v = value & 0xFFFF
        hi = (v >> 8) & 0xFF
        lo = v & 0xFF
        if byteorder == "big":
            return [hi, lo]
        if byteorder == "little":
            return [lo, hi]
        raise ValueError(f"Unsupported byteorder: {byteorder}")

    @staticmethod
    def _split_fixed_point(value: float, decimals: int = 3) -> Tuple[int, int]:
        """将形如 3.232 的数值拆成两个 int16 寄存器：整数部分与小数部分。

        图2里 3.232 对应 HEX: 0x3,0xE8（十进制：3 和 232）。
        这是一种常见的定点数表示：
            reg0 = int(value)
            reg1 = round((value - int(value)) * 10**decimals)
        """
        if decimals < 0:
            raise ValueError("decimals must be >= 0")

        sign = -1 if value < 0 else 1
        abs_v = abs(value)

        int_part = int(abs_v)
        frac_scale = 10 ** decimals
        frac_part = int(round((abs_v - int_part) * frac_scale))

        # 处理四舍五入导致的小数进位
        if frac_part >= frac_scale:
            int_part += 1
            frac_part -= frac_scale

        if sign < 0:
            int_part = -int_part
            frac_part = -frac_part

        return int_part, frac_part

    def enable_end_modbus_rtu_master(
        self,
        device: int = 1,
        baudrate: int = 115200,
        timeout_100ms: int = 20,
        disable_rm_plus: bool = True,
    ) -> None:
        """启用“ModBus-RTU末端主站”（图2第一行）。

        Args:
            device: Modbus 从站地址（图2“目标设备 1”）
            baudrate: 波特率（图2 115200）
            timeout_100ms: 超时时间，单位 100ms（图2 20*100ms=2s）
            disable_rm_plus: 若末端正在使用 RM+ 生态协议（夹爪协议），建议先禁用。
                            文档说明“夹爪控制协议与末端modbus功能互斥”。
        """

        # 夹爪(RM+)协议与末端Modbus互斥：需要原始Modbus时，先关掉RM+协议。
        if disable_rm_plus:
            tag = self.robot.rm_set_rm_plus_mode(0)
            if tag != 0:
                print(f"\n[WARN] rm_set_rm_plus_mode(0) failed, code: {tag}\n")
            time.sleep(0.05)

        tag = self.robot.rm_set_modbus_mode(self._modbus_port, baudrate, timeout_100ms)
        if tag != 0:
            raise RuntimeError(
                f"rm_set_modbus_mode(port={self._modbus_port}, baudrate={baudrate}, timeout={timeout_100ms}) failed, code: {tag}")

        self._modbus_device = int(device)
        self._modbus_rtu_enabled = True
        print(
            f"\nModbus-RTU (end master) enabled: port={self._modbus_port}, device={self._modbus_device}, baudrate={baudrate}, timeout={timeout_100ms}*100ms\n")

    def _modbus_write_holding_registers_u16(self, address: int, regs: List[int], byteorder: str = "big") -> int:
        """按“寄存器(int16)”语义写保持寄存器（内部自动转换为byte数组）。"""
        if not getattr(self, "_modbus_rtu_enabled", False):
            raise RuntimeError("Modbus-RTU is not enabled. Call enable_end_modbus_rtu_master() first.")
        if not regs:
            raise ValueError("regs must not be empty")

        write_params = rm_peripheral_read_write_params_t(
            port=self._modbus_port,
            address=int(address),
            device=int(self._modbus_device),
            num=int(len(regs)),
        )

        data_bytes: List[int] = []
        for r in regs:
            data_bytes.extend(self._int16_to_modbus_bytes(int(r), byteorder=byteorder))

        tag = self.robot.rm_write_registers(write_params, data_bytes)
        return tag

    def _modbus_write_single_register(self, address: int, value: int) -> int:
        """写单个保持寄存器（int16）。"""
        if not getattr(self, "_modbus_rtu_enabled", False):
            raise RuntimeError("Modbus-RTU is not enabled. Call enable_end_modbus_rtu_master() first.")

        write_params = rm_peripheral_read_write_params_t(
            port=self._modbus_port,
            address=int(address),
            device=int(self._modbus_device),
        )
        tag = self.robot.rm_write_single_register(write_params, int(value))
        return tag

    def gripper_modbus_set_opening(self, opening: float, decimals: int = 3) -> None:
        """写入夹爪开口量（图2：写 258，地址数 2）。

        opening=3.232  -> 写寄存器 [3, 232]  (HEX: 0x3,0xE8)
        opening=0.0    -> 写寄存器 [0, 0]    (HEX: 0x0,0x0)
        """
        int_part, frac_part = self._split_fixed_point(opening, decimals=decimals)

        tag = self._modbus_write_holding_registers_u16(
            address=self._gripper_pos_addr,
            regs=[int_part, frac_part],
            byteorder="big",
        )
        if tag != 0:
            raise RuntimeError(
                f"rm_write_registers(addr={self._gripper_pos_addr}, num=2, opening={opening}) failed, code: {tag}")

    def gripper_modbus_execute(self, cmd: int = 1) -> None:
        """执行夹爪动作（图2：写 264，地址数 1，值 1）。"""
        tag = self._modbus_write_single_register(self._gripper_cmd_addr, cmd)
        if tag != 0:
            raise RuntimeError(
                f"rm_write_single_register(addr={self._gripper_cmd_addr}, value={cmd}) failed, code: {tag}")

    def gripper_modbus_open(self, opening: float = 3.232, settle_s: float = 0.3, move_s: float = 2.0) -> None:
        """按图2协议打开夹爪（写开口量 -> 等待 -> 执行）。"""
        self.gripper_modbus_set_opening(opening)
        time.sleep(settle_s)
        self.gripper_modbus_execute(1)
        time.sleep(move_s)

    def gripper_modbus_close(self, opening: float = 0.0, settle_s: float = 0.3, move_s: float = 2.0) -> None:
        """按图2协议闭合夹爪（写开口量 -> 等待 -> 执行）。"""
        self.gripper_modbus_set_opening(opening)
        time.sleep(settle_s)
        self.gripper_modbus_execute(1)
        time.sleep(move_s)

    def gripper_modbus_open_close_loop(
        self,
        open_value: float = 3.232,
        close_value: float = 0.0,
        repeat: int = 111,
    ) -> None:
        """复现图2的“开合循环”思路（便于快速验证通讯与寄存器映射）。"""
        for _ in range(int(repeat)):
            # close
            self.gripper_modbus_set_opening(close_value)
            time.sleep(0.3)
            self.gripper_modbus_execute(1)

            # open（图2中这里做了2次，这里保留一次即可；若需要可改为2）
            time.sleep(0.3)
            self.gripper_modbus_set_opening(open_value)
            time.sleep(0.5)
            self.gripper_modbus_execute(1)
            time.sleep(0.3)



    # ---------------------------------------------------------------------
    # 强脑夹爪（示例：地址 1010，地址数 6）
    # ---------------------------------------------------------------------
    def qiangnao_gripper_write_regs(self, regs: List[int], settle_s: float = 0.5) -> None:
        """按截图写强脑夹爪寄存器（保持寄存器，起始地址1010，写6个寄存器）。

        截图示例逻辑：
            写 1010, num=6, 值=0,0,0,0,0,0
            等待 0.5s
            写 1010, num=6, 值=0,57,72,100,100,100
            等待 0.5s

        Args:
            regs: 需要写入的 6 个 int16 寄存器值（范围 -32768~32767）。
            settle_s: 写完后等待时间（秒），用于给外设处理动作/通讯稳定。
        """
        if len(regs) != self._qiangnao_cmd_len:
            raise ValueError(
                f"qiangnao regs length must be {self._qiangnao_cmd_len}, got {len(regs)}")

        tag = self._modbus_write_holding_registers_u16(
            address=self._qiangnao_base_addr,
            regs=[int(v) for v in regs],
            byteorder="big",
        )
        if tag != 0:
            raise RuntimeError(
                f"rm_write_registers(addr={self._qiangnao_base_addr}, num={self._qiangnao_cmd_len}, regs={regs}) failed, code: {tag}")
        time.sleep(settle_s)

    def qiangnao_gripper_reset_loop(
        self,
        repeat: int = 50,
        regs: List[int] | None = None,
        settle_s: float = 0.02,
    ) -> None:
        """复位/闭合循环：重复写入“复位命令”多次。

        你的需求：
            - 执行总循环次数（比如 100 次）
            - 并且在每次开合前增加一个“复位循环 50 次”

        这里的“复位”默认就是写 6 个寄存器全 0（等价于截图第一条的写法）。
        若你的强脑协议里“复位”不是全0，可以传入 regs 覆盖。

        Args:
            repeat: 循环次数（例如 50）。
            regs: 6 个寄存器的复位值；默认全0。
            settle_s: 每次写入后的等待时间（秒）。默认给一个较短的间隔，避免总耗时过长；
                      如需严格复刻截图（每次都等 0.5s），可将其改为 0.5。
        """
        if regs is None:
            regs = [0] * self._qiangnao_cmd_len
        if len(regs) != self._qiangnao_cmd_len:
            raise ValueError(
                f"qiangnao reset regs length must be {self._qiangnao_cmd_len}, got {len(regs)}")

        for _ in range(int(repeat)):
            self.qiangnao_gripper_write_regs(regs, settle_s=settle_s)

    def qiangnao_gripper_open(
        self,
        regs: List[int] | None = None,
        settle_s: float = 0.5,
        reset_repeat: int = 50,
        reset_settle_s: float = 0.02,
    ) -> None:
        """强脑夹爪打开示例（默认使用截图第二条的写入值）。

        默认逻辑：
            先执行 reset_repeat 次复位（写全0） -> 再写打开命令

        Args:
            regs: 6 个寄存器的打开命令值；不传则使用 [0,57,72,100,100,100]。
            settle_s: 写“打开命令”后的等待时间（秒），用于给外设动作时间（截图中是 0.5s）。
            reset_repeat: 打开前的“复位循环”次数（默认 50 次）。
            reset_settle_s: 复位循环每次写入后的等待时间（秒）。
        """
        if regs is None:
            regs = [0, 57, 72, 100, 100, 100]

        # 先复位循环（默认50次），再写打开命令
        if int(reset_repeat) > 0:
            self.qiangnao_gripper_reset_loop(
                repeat=int(reset_repeat),
                regs=[0] * self._qiangnao_cmd_len,
                settle_s=float(reset_settle_s),
            )
        self.qiangnao_gripper_write_regs(regs, settle_s=settle_s)

    def qiangnao_gripper_close(
        self,
        regs: List[int] | None = None,
        settle_s: float = 0.5,
        repeat: int = 1,
    ) -> None:
        """强脑夹爪闭合示例（默认写全0）。

        Args:
            regs: 6 个寄存器的闭合/复位命令值；不传则使用全0。
            settle_s: 每次写入后的等待时间（秒）。
            repeat: 写入重复次数（例如要做“复位循环50次”，可设为 50）。
        """
        if regs is None:
            regs = [0] * self._qiangnao_cmd_len
        if len(regs) != self._qiangnao_cmd_len:
            raise ValueError(
                f"qiangnao close regs length must be {self._qiangnao_cmd_len}, got {len(regs)}")

        for _ in range(int(repeat)):
            self.qiangnao_gripper_write_regs(regs, settle_s=settle_s)

    def qiangnao_gripper_open_close_loop(
        self,
        open_regs: List[int] | None = None,
        close_regs: List[int] | None = None,
        repeat: int = 100,
        reset_repeat: int = 50,
        reset_settle_s: float = 0.02,
        settle_s: float = 0.5,
        close_after_open: bool = False,
        progress_every: int = 10,
    ) -> None:
        """强脑夹爪开合循环（加入总循环次数 + 复位循环次数）。

        按你的截图，“一次循环”可以理解为：
            1) 复位/闭合（写全0）
            2) 打开（写 [0,57,72,100,100,100]）

        本函数在此基础上增加：
            - repeat：总循环次数（比如 100）
            - reset_repeat：每次循环里复位写入重复次数（比如 50）

        Args:
            open_regs: 打开命令 6 寄存器（默认 [0,57,72,100,100,100]）。
            close_regs: 复位/闭合命令 6 寄存器（默认全0）。
            repeat: 总循环次数（默认 100）。
            reset_repeat: 每次循环内复位写入次数（默认 50）。
            reset_settle_s: 复位循环每次写入后的等待（秒）。
            settle_s: 写打开命令后的等待（秒），截图中是 0.5s。
            close_after_open: 是否在“打开后”再执行一次复位循环（默认 False，保持与截图一致）。
            progress_every: 进度打印间隔（默认每10次打印一次；设为0可关闭）。
        """
        if open_regs is None:
            open_regs = [0, 57, 72, 100, 100, 100]
        if close_regs is None:
            close_regs = [0] * self._qiangnao_cmd_len

        if len(open_regs) != self._qiangnao_cmd_len:
            raise ValueError(
                f"qiangnao open_regs length must be {self._qiangnao_cmd_len}, got {len(open_regs)}")
        if len(close_regs) != self._qiangnao_cmd_len:
            raise ValueError(
                f"qiangnao close_regs length must be {self._qiangnao_cmd_len}, got {len(close_regs)}")

        total = int(repeat)
        for i in range(total):
            if int(progress_every) > 0 and (i == 0 or (i + 1) % int(progress_every) == 0 or (i + 1) == total):
                print(f"[QIANGNAO] cycle {i + 1}/{total} ...")

            # 复位循环（例如 50 次）
            if int(reset_repeat) > 0:
                self.qiangnao_gripper_reset_loop(
                    repeat=int(reset_repeat),
                    regs=close_regs,
                    settle_s=float(reset_settle_s),
                )

            # 打开命令
            self.qiangnao_gripper_write_regs(open_regs, settle_s=settle_s)

            # 可选：打开后再复位一次（形成完整的“开->合”闭环）
            if close_after_open and int(reset_repeat) > 0:
                self.qiangnao_gripper_reset_loop(
                    repeat=int(reset_repeat),
                    regs=close_regs,
                    settle_s=float(reset_settle_s),
                )



    def movej(self, joint, v=20, r=0, connect=0, block=1):
        """
        Perform movej motion.

        Args:
            joint (list of float): Joint positions.
            v (float, optional): Speed of the motion. Defaults to 20.
            connect (int, optional): Trajectory connection flag. Defaults to 0.
            block (int, optional): Whether the function is blocking (1 for blocking, 0 for non-blocking). Defaults to 1.
            r (float, optional): Blending radius. Defaults to 0.

        Returns:
            None
        """
        movej_result = self.robot.rm_movej(joint, v, r, connect, block)
        if movej_result == 0:
            print("\nmovej motion succeeded\n")
        else:
            print("\nmovej motion failed, Error code: ", movej_result, "\n")

    def set_gripper_pick_on(self, speed, force, block=True, timeout=30):
        """
        Perform continuous force-controlled gripping with the gripper.

        Args:
            speed (int): Speed of the gripper.
            force (int): Force applied by the gripper.
            block (bool, optional): Whether the function is blocking. Defaults to True.
            timeout (int, optional): Timeout duration. Defaults to 30.

        Returns:
            None
        """
        gripper_result = self.robot.rm_set_gripper_pick_on(speed, force, block, timeout)
        if gripper_result == 0:
            print("\nGripper continuous force control gripping succeeded\n")
        else:
            print("\nGripper continuous force control gripping failed, Error code: ", gripper_result, "\n")
        time.sleep(2)

    def set_gripper_release(self, speed, block=True, timeout=30):
        """
        Release the gripper.

        Args:
            speed (int): Speed of the gripper release.
            block (bool, optional): Whether the function is blocking. Defaults to True.
            timeout (int, optional): Timeout duration. Defaults to 30.

        Returns:
            None
        """
        gripper_result = self.robot.rm_set_gripper_release(speed, block, timeout)
        if gripper_result == 0:
            print("\nGripper release succeeded\n")
        else:
            print("\nGripper release failed, Error code: ", gripper_result, "\n")
        time.sleep(2)


def main():
    #  可选：
    #   "RM_PLUS"        : 使用 SDK 自带 rm_set_gripper_* 高层接口（RM+协议）
    #   "DEMO_258_264"   : 图2示例（写 258/264）
    #   "QIANGNAO_1010"  : 强脑示例（写 1010，地址数 6，如截图）
    # GRIPPER_MODE = "QIANGNAO_1010"
    GRIPPER_MODE = "DEMO_258_264"

    # -----------------------------------------------------------------
    # 用户需求：增加“总循环次数”和“复位循环次数”
    #   - 开合总循环次数：例如 100 次
    #   - 复位循环：例如 50 次（每次循环里写复位命令 50 次）
    # -----------------------------------------------------------------
    RUN_GRIPPER_LOOP_TEST = True   # True: 只做夹爪开合循环（不做抓取放置动作）
    LOOP_TOTAL = 100               # 开合总循环次数
    RESET_CYCLES = 50              # 每次循环内的复位写入次数
    RESET_SETTLE_S = 0.02          # 复位循环每次写入后的等待（秒）；需要完全按截图可改为 0.5
    OPEN_SETTLE_S = 0.5            # 打开命令写入后的等待（秒）；截图为 0.5

    # Create a robot arm controller instance and connect to the robot arm
    robot_controller = RobotArmController("192.168.7.2", 8080, 3)

    # Get API version
    print("\nAPI Version: ", rm_api_version(), "\n")

    # Move to a safe pose before loop (可按现场调整)
    robot_controller.movej([90, 90, 30, 0, 60, 0])

    # If using Modbus-RTU, enable end master first
    if GRIPPER_MODE in ("DEMO_258_264", "QIANGNAO_1010"):
        # ModBus-RTU 末端主站（port=1）, 目标设备(device)=1, 波特率 115200, 超时 20*100ms
        robot_controller.enable_end_modbus_rtu_master(device=1, baudrate=115200, timeout_100ms=20)

    # ----------------------------
    # 夹爪开合循环测试（100次+复位50次）
    # ----------------------------
    if RUN_GRIPPER_LOOP_TEST:
        if GRIPPER_MODE == "QIANGNAO_1010":
            robot_controller.qiangnao_gripper_open_close_loop(
                repeat=LOOP_TOTAL,
                reset_repeat=RESET_CYCLES,
                reset_settle_s=RESET_SETTLE_S,
                settle_s=OPEN_SETTLE_S,
                close_after_open=False,  # 与截图一致：每轮先复位再打开；下一轮开始会再次复位
            )
        elif GRIPPER_MODE == "DEMO_258_264":
            robot_controller.gripper_modbus_open_close_loop(
                open_value=3.232,
                close_value=0.0,
                repeat=LOOP_TOTAL,
            )
        else:
            # RM+ 协议：这里用“夹取->松开”形成开合循环
            for i in range(int(LOOP_TOTAL)):
                print(f"[RM_PLUS] cycle {i + 1}/{int(LOOP_TOTAL)} ...")
                robot_controller.set_gripper_pick_on(500, 200)
                robot_controller.set_gripper_release(500)

        robot_controller.disconnect()
        return

    # -----------------------------------------------------------------
    # 原来的单次抓取/放置示例（保留）
    # -----------------------------------------------------------------
    if GRIPPER_MODE == "DEMO_258_264":
        robot_controller.gripper_modbus_close(opening=0.0)
    elif GRIPPER_MODE == "QIANGNAO_1010":
        robot_controller.qiangnao_gripper_close()
    else:
        robot_controller.set_gripper_pick_on(500, 200)

    robot_controller.movej([0, 90, 30, 0, 60, 0])

    if GRIPPER_MODE == "DEMO_258_264":
        robot_controller.gripper_modbus_open(opening=3.232)
    elif GRIPPER_MODE == "QIANGNAO_1010":
        robot_controller.qiangnao_gripper_open()
    else:
        robot_controller.set_gripper_release(500)

    robot_controller.movej([90, 90, 30, 0, 60, 0])
    robot_controller.disconnect()


if __name__ == "__main__":
    main()
