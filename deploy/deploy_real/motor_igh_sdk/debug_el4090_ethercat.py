#!/usr/bin/env python3
"""Diagnose the EtherCAT-CAN board without enabling motor control.

Usage:
    sudo /path/to/python debug_el4090_ethercat.py [ifname] [--probe-preop]

The motor speed setting is fixed at 0 rpm. This script never requests OP,
writes motor PDO output, or sends process data / CAN motor commands. It only
discovers slaves, attempts PDO mapping, and reads slave states. Consequently,
it is not a stop command for a motor that is already running. The optional
--probe-preop requests PREOP only and reads additional ESC registers.
"""

import argparse
import sys


TARGET_SPEED_RPM = 0.0
STATE_NAMES = {1: "INIT", 2: "PREOP", 3: "BOOT", 4: "SAFEOP", 8: "OP"}


def print_error(error):
    print(f"  {type(error).__name__}: {error!r}")
    for detail in getattr(error, "error_list", []):
        print(f"  Detail: {type(detail).__name__}: {detail!r}")
        for field in ("slave_pos", "index", "subindex", "abort_code", "error_code", "desc"):
            if hasattr(detail, field):
                value = getattr(detail, field)
                if isinstance(value, int):
                    value = f"{value} (0x{value:x})"
                print(f"    {field}: {value}")


def print_slave_states(master, pysoem, stage):
    print(f"\n--- {stage} ---")
    try:
        master.read_state()
    except Exception as error:
        print("Could not refresh slave states; values below may be stale.")
        print_error(error)

    for i, slave in enumerate(master.slaves):
        state = slave.state
        state_name = STATE_NAMES.get(state & 0x0F, "UNKNOWN")
        if state & 0x10:
            state_name += " + ERROR"
        print(f"Slave {i}: {slave.name!r}")
        print(f"  Manufacturer=0x{slave.man:08x}, Product=0x{slave.id:08x}, Revision=0x{slave.rev:08x}")
        print(f"  State=0x{state:02x} ({state_name}), AL status=0x{slave.al_status:04x}")
        decode = getattr(pysoem, "al_status_code_to_string", None)
        if decode is not None:
            print(f"  AL message: {decode(slave.al_status)}")
        print(f"  PDO: IN={len(slave.input)} bytes, OUT={len(slave.output)} bytes")


def print_esc_registers(master, stage):
    """Read ESC registers without writing configuration or motor output."""
    print(f"\n--- ESC registers: {stage} ---")
    registers = (
        (0x0021, 1, "Register write protection (bit 0)"),
        (0x0031, 1, "ESC write protection (bit 0)"),
        (0x0120, 2, "AL control (requested state)"),
        (0x0130, 2, "AL status (actual state)"),
        (0x0134, 2, "AL status code"),
        (0x0440, 2, "Process-data watchdog status"),
        (0x0443, 1, "PDI watchdog counter"),
        (0x0800, 32, "SyncManagers 0-3 (raw bytes)"),
    )
    for i, slave in enumerate(master.slaves):
        print(f"Slave {i}:")
        read_register = getattr(slave, "_fprd", None)
        if read_register is None:
            print("  This PySOEM build does not expose ESC register reads.")
            continue
        for address, size, label in registers:
            try:
                raw = read_register(address, size)
                value = f"0x{int.from_bytes(raw, 'little'):0{size * 2}x}" if size <= 2 else raw.hex(" ")
                print(f"  0x{address:04x} {label}: {value}")
            except Exception as error:
                print(f"  0x{address:04x} {label}: read failed")
                print_error(error)


def probe_preop(master, pysoem):
    print_esc_registers(master, "before explicit PREOP request")
    print("\nRequesting PREOP only (0x02); no OP or motor commands.")
    master.state = pysoem.PREOP_STATE
    wkc = master.write_state()
    print(f"PREOP request working counter: {wkc}")
    actual = master.state_check(pysoem.PREOP_STATE, 1000000)
    print(f"PREOP state_check result: 0x{actual:02x}")
    print_slave_states(master, pysoem, "After explicit PREOP request")
    print_esc_registers(master, "after explicit PREOP request")
    # master.write_state() uses broadcast addressing. Test configured-address
    # writes separately if a slave has not reached PREOP; request PREOP only.
    for i, slave in enumerate(master.slaves):
        if slave.state == pysoem.PREOP_STATE:
            continue
        print(f"\nSlave {i}: requesting PREOP via configured-address write.")
        try:
            slave.state = pysoem.PREOP_STATE
            wkc = slave.write_state()
            print(f"Slave {i}: configured-address PREOP working counter: {wkc}")
            actual = slave.state_check(pysoem.PREOP_STATE, 1000000)
            print(f"Slave {i}: configured-address state_check: 0x{actual:02x}")
        except Exception as error:
            print_error(error)
        print_slave_states(master, pysoem, f"After configured-address PREOP request for slave {i}")
        print_esc_registers(master, f"after configured-address PREOP request for slave {i}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ifname", nargs="?", default="enp86s0", help="EtherCAT interface (default: enp86s0)")
    parser.add_argument("--probe-preop", action="store_true", help="Explicitly request PREOP only and read ESC diagnostics; never request OP")
    args = parser.parse_args(argv)

    try:
        import pysoem
    except ImportError:
        print("PySOEM is not installed in this Python environment.", file=sys.stderr)
        return 1

    print(f"Interface: {args.ifname}")
    print(f"PySOEM: {getattr(pysoem, '__version__', 'unknown')}, path: {getattr(pysoem, '__file__', 'unknown')}")
    print(f"Motor speed setting: {TARGET_SPEED_RPM:.1f} rpm (fixed).")
    print("Diagnostic only: no OP request, no motor commands, no process-data transmission.")
    print("This diagnostic does not actively stop an already-running motor.")

    master = pysoem.Master()
    opened = False
    try:
        master.open(args.ifname)
        opened = True
        print(f"Automatic-state-change override: {getattr(master, 'manual_state_change', 'unknown')}")
        discovered = master.config_init()
        print(f"Found {discovered} slaves.")
        if discovered <= 0:
            print("No slaves found. Check interface, board power, cable, and EtherCAT IN port.")
            return 1

        print_slave_states(master, pysoem, "After config_init / before config_map")
        if args.probe_preop:
            probe_preop(master, pysoem)
        for i, slave in enumerate(master.slaves):
            # Match the SDK's initialization without changing PDO assignments.
            if hasattr(slave, "_disable_complete_access"):
                slave._disable_complete_access()
                print(f"Slave {i}: SDO Complete Access disabled.")
            elif hasattr(slave, "coedetails"):
                try:
                    slave.coedetails = int(slave.coedetails) & ~0x08
                    print(f"Slave {i}: SDO Complete Access disabled via coedetails.")
                except Exception as error:
                    print(f"Slave {i}: could not disable SDO Complete Access.")
                    print_error(error)
            else:
                print(f"Slave {i}: this PySOEM build has no Complete Access disable helper.")

        print("\nCalling config_map()...")
        try:
            size = master.config_map()
        except Exception as error:
            print("config_map raised an exception:")
            print_error(error)
            print_slave_states(master, pysoem, "After config_map exception")
            return 1

        print(f"PDO map size: {size} bytes")
        print_slave_states(master, pysoem, "After config_map")
        if args.probe_preop:
            print_esc_registers(master, "after config_map")
        if size <= 0:
            print("RESULT: no process-data bytes mapped; motor control was not started.")
            if not args.probe_preop:
                print("Next diagnostic: run again with --probe-preop (PREOP only; no motor commands).")
            return 1
        print("RESULT: PDO mapping returned a positive size. OP and motor control were not tested.")
        return 0
    except Exception as error:
        print("Diagnostic failed:")
        print_error(error)
        return 1
    finally:
        if opened:
            try:
                master.close()
                print("EtherCAT interface closed.")
            except Exception as error:
                print("Could not close EtherCAT interface:")
                print_error(error)


if __name__ == "__main__":
    sys.exit(main())
