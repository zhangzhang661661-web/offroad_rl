#!/usr/bin/python3
"""同一50/50路面内，两组各施加每轮固定驱动扭矩并比较。"""
from experiment import main
from fixed_tests import summarize

if __name__ == "__main__":
    summarize(main("traction_test"), "traction_test")
