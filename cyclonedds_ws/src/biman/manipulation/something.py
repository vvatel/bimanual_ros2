import numpy as np

if __name__ == "__main__":
    ret_array = [False for _ in range(31)]
    ret_array[10] = True

    print(ret_array)

    ret_array = [0.0 for _ in range(31)]
    ret_array[10] = -22.74 * (np.pi / 180.0)
    print(ret_array)
    pass
