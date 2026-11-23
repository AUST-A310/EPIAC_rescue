"""Run on MaixCAM2 before the match with the diagnostic firmware. No actuator requests."""
from rescue_cboard import CBoard, Capability


def main():
    with CBoard.open_maix() as board:
        info = board.connect()
        print("session:", info.session, "capabilities:", info.capabilities)
        if board.supports(Capability.EXTENDED_CONTROL):
            print("applied profile:", board.profile)
            print("timestamped feedback:", board.read_feedback())
        print("match and wheels:", board.read_status())
        print("power and UART:", board.read_diagnostics())
        print("IMU and magnetometer:", board.read_auxiliary())
        print("servo identity and feedback:", board.read_servo())


if __name__ == "__main__":
    main()
