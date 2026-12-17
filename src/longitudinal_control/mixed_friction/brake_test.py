#!/usr/bin/python3
"""同一50/50路面内，先加速，再施加每轮固定制动指令并比较。"""
from experiment import main
from fixed_tests import summarize

if __name__ == "__main__":
    summarize(main("brake_test"), "brake_test")
