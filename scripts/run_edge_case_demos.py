#!/usr/bin/env python3
"""Interactive Master Runner for Edge-Case Demonstrations.

Provides a unified menu to trigger and display all 4 edge-case scenarios:
1. Dynamic Obstacle Injection (spawn_test_obstacle.py)
2. 4-Way Main Corridor Deadlock (demo_corridor_deadlock.py)
3. 3-Way Narrow Junction Mutex Contention (demo_narrow_corridor_mutex.py)
4. Chaos Monkey Mid-Maneuver AMR Strike (demo_random_amr_kill.py)
"""

import os
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
SIH_ROOT = SCRIPT_DIR.parent

# ANSI Formatting
BOLD = "\033[1m"
RESET = "\033[0m"
CYAN = "\033[96m"
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
MAGENTA = "\033[95m"


def clear_screen():
    os.system("clear" if os.name == "posix" else "cls")


def print_header():
    clear_screen()
    print(f"{BOLD}{CYAN}========================================================================{RESET}")
    print(f"{BOLD}{CYAN}       SIH MULTI-AMR FLEET — HACKATHON LIVE DEMONSTRATOR MENU          {RESET}")
    print(f"{BOLD}  Decentralized Coordination Architecture: Co-WHCA* + ORCA + Mutex + CBBA{RESET}")
    print(f"{BOLD}{CYAN}========================================================================{RESET}\n")


def run_scenario_1():
    print(f"\n{BOLD}{GREEN}--- [SCENARIO 1] DYNAMIC OBSTACLE INJECTION & REROUTING ---{RESET}")
    print(f"• Algorithm:  LiDAR raycast -> BlockageDetectorNode (TTL) -> WHCA* replan")
    print(f"• Gazebo Tip: Keep camera focused on the moving AMR to see the box appear.")
    robot = input("Enter robot to target [auto/robot_1/robot_2/robot_3/robot_4] (default: auto): ").strip() or "auto"
    ahead = input("Lookahead distance in meters (default: 3.0): ").strip() or "3.0"
    cmd = [sys.executable, str(SCRIPT_DIR / "spawn_test_obstacle.py"), "--robot", robot, "--ahead", ahead]
    subprocess.run(cmd)
    input(f"\n{YELLOW}Press [Enter] to return to menu...{RESET}")


def run_scenario_2():
    print(f"\n{BOLD}{GREEN}--- [SCENARIO 2] 4-WAY LONG CORRIDOR CONVERGENCE ---{RESET}")
    print(f"• Setup:      Robot 1 & 2 Head-On + Robot 3 Tailgater + Robot 4 Aisle Merge")
    print(f"• Algorithms: Co-WHCA* 4D Space-Time Reservations + Reciprocal ORCA (VO)")
    print(f"• Gazebo Tip: Zoom camera to Long Corridor MC-NS-W: x = -7.5, y = 0.0, z = 14.0")
    print("\nHow would you like to run Scenario 2?")
    print("  [1] Inject tasks into currently RUNNING 4-AMR simulation")
    print("  [2] LAUNCH a fresh Gazebo simulation spawned in Scenario 2 poses")
    choice = input("Enter [1 or 2] (default: 1): ").strip() or "1"
    
    if choice == "2":
        cmd = [sys.executable, str(SCRIPT_DIR / "demo_corridor_deadlock.py"), "--launch"]
    else:
        cmd = [sys.executable, str(SCRIPT_DIR / "demo_corridor_deadlock.py")]
    subprocess.run(cmd)
    input(f"\n{YELLOW}Press [Enter] to return to menu...{RESET}")


def run_scenario_3():
    print(f"\n{BOLD}{MAGENTA}--- [SCENARIO 3] 3-WAY NARROW JUNCTION MUTEX CONTENTION ---{RESET}")
    print(f"• Setup:      3 AMRs in central shelf aisles contesting for NJ-MC (capacity = 1)")
    print(f"• Algorithms: Ricart-Agrawala Corridor Mutex + Lamport Clocks + Approach Gating")
    print(f"• Gazebo Tip: Zoom camera to Central Shelves: x = 0.0, y = 0.0, z = 12.0")
    print("\nHow would you like to run Scenario 3?")
    print("  [1] Inject tasks into currently RUNNING 4-AMR simulation")
    print("  [2] LAUNCH a fresh Gazebo simulation spawned in Scenario 3 poses")
    choice = input("Enter [1 or 2] (default: 1): ").strip() or "1"
    
    if choice == "2":
        cmd = [sys.executable, str(SCRIPT_DIR / "demo_narrow_corridor_mutex.py"), "--launch"]
    else:
        cmd = [sys.executable, str(SCRIPT_DIR / "demo_narrow_corridor_mutex.py")]
    subprocess.run(cmd)
    input(f"\n{YELLOW}Press [Enter] to return to menu...{RESET}")


def run_scenario_4():
    print(f"\n{BOLD}{RED}--- [SCENARIO 4] CHAOS MONKEY: MID-MANEUVER AMR STRIKE ---{RESET}")
    print(f"• Setup:      Kills/stalls an AMR right while robots are actively maneuvering")
    print(f"• Algorithms: PeerTracker watchdog + LiDAR static obstacle mapping + WHCA* detour")
    print(f"• Gazebo Tip: Watch the disabled AMR halt and peers steer safely around it.")
    print("\nHow would you like to run Scenario 4?")
    print("  [1] Attack currently RUNNING 4-AMR simulation while robots are maneuvering")
    print("  [2] LAUNCH a fresh simulation first, then strike mid-maneuver")
    choice = input("Enter [1 or 2] (default: 1): ").strip() or "1"
    mode = input("Failure mode [stall/kill] (default: stall): ").strip() or "stall"
    trigger = input("Trigger mode [proximity/time/now] (default: proximity): ").strip() or "proximity"
    
    cmd = [sys.executable, str(SCRIPT_DIR / "demo_random_amr_kill.py"), "--mode", mode, "--trigger", trigger]
    if choice == "2":
        cmd.append("--launch")
    subprocess.run(cmd)
    input(f"\n{YELLOW}Press [Enter] to return to menu...{RESET}")


def main():
    while True:
        print_header()
        print(" Choose an Edge-Case Demonstration to Run:\n")
        print(f"  {BOLD}[1]{RESET} Dynamic Obstacle Injection       {GREEN}(LiDAR detection & WHCA* detour){RESET}")
        print(f"  {BOLD}[2]{RESET} 4-Way Main Corridor Deadlock      {CYAN}(Head-on + Tailgate + Aisle Merge){RESET}")
        print(f"  {BOLD}[3]{RESET} 3-Way Narrow Junction Mutex      {MAGENTA}(Ricart-Agrawala single-lane lock){RESET}")
        print(f"  {BOLD}[4]{RESET} Chaos Monkey AMR Failure         {RED}(Mid-maneuver failure & recovery){RESET}")
        print(f"  {BOLD}[Q]{RESET} Exit\n")

        choice = input(f"{BOLD}Enter selection [1-4 or Q]: {RESET}").strip().lower()
        if choice == "1":
            run_scenario_1()
        elif choice == "2":
            run_scenario_2()
        elif choice == "3":
            run_scenario_3()
        elif choice == "4":
            run_scenario_4()
        elif choice in ("q", "quit", "exit"):
            print(f"\n{BOLD}Exiting Edge-Case Demonstrator. Good luck with the hackathon!{RESET}\n")
            break


if __name__ == "__main__":
    main()
