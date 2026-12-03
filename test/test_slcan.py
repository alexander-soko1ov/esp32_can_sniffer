#!/usr/bin/env python3
import can

with can.Bus(
    interface="slcan",
    channel="/dev/ttyUSB0",
    bitrate=500000,        # скорость CAN-шины
    ttyBaudrate=115200,    # скорость UART (не путать с bitrate!)
) as bus:
    print("Слушаю шину... Ctrl+C для выхода\n")
    for msg in bus:        # блокирующий итератор
        print(msg)
