import numpy as np


"""
    停机坪标识和设备标识牌的图案，用 AprilTag
    ---编码取自 https://github.com/AprilRobotics/apriltag （BSD-2-Clause），只留了前面几十个
    ---停机坪：外圈一个 tagCustom48h12，它中间空着 2 x 2 格，正好放一个小的 tag36h11，两个编号相同
"""

# 前 64 个：停机坪外圈的大码
CUSTOM48H12 = [
    0xd6c8ae76dff0, 0xd6c8e905e5b5, 0xd6c92394eb7a, 0xd6c95e23f13f, 0xd6c998b2f704, 0xd6c9d341fcc9,
    0xd6ca0dd1028e, 0xd6ca48600853, 0xd6ca82ef0e18, 0xd6cabd7e13dd, 0xd6caf80d19a2, 0xd6cb329c1f67,
    0xd6cb6d2b252c, 0xd6cba7ba2af1, 0xd6cc1cd8367b, 0xd6cc57673c40, 0xd6cc91f64205, 0xd6cccc8547ca,
    0xd6cd41a35354, 0xd6cdb6c15ede, 0xd6cdf15064a3, 0xd6ce2bdf6a68, 0xd6ce666e702d, 0xd6cea0fd75f2,
    0xd6cedb8c7bb7, 0xd6cf161b817c, 0xd6cf50aa8741, 0xd6cf8b398d06, 0xd6cfc5c892cb, 0xd6d000579890,
    0xd6d03ae69e55, 0xd6d07575a41a, 0xd6d0b004a9df, 0xd6d0ea93afa4, 0xd6d12522b569, 0xd6d19a40c0f3,
    0xd6d1d4cfc6b8, 0xd6d249edd242, 0xd6d2f99ae391, 0xd6d33429e956, 0xd6d36eb8ef1b, 0xd6d3a947f4e0,
    0xd6d3e3d6faa5, 0xd6d41e66006a, 0xd6d458f5062f, 0xd6d493840bf4, 0xd6d4ce1311b9, 0xd6d543311d43,
    0xd6d57dc02308, 0xd6d5f2de2e92, 0xd6d62d6d3457, 0xd6d667fc3a1c, 0xd6d6dd1a45a6, 0xd6d717a94b6b,
    0xd6d752385130, 0xd6d7c7565cba, 0xd6d801e5627f, 0xd6d83c746844, 0xd6d8b19273ce, 0xd6d8ec217993,
    0xd6d9d65d90a7, 0xd6da10ec966c, 0xd6da4b7b9c31, 0xd6dac099a7bb,
]
CUSTOM48H12_X = [-2, -1, 0, 1, 2, 3, 4, 5, 6, 1, 2, 3, 7, 7, 7, 7, 7, 7, 7, 7, 7, 4, 4, 4, 7, 6, 5, 4, 3, 2, 1, 0, -1,
           4, 3, 2, -2, -2, -2, -2, -2, -2, -2, -2, -2, 1, 1, 1]
CUSTOM48H12_Y = [-2, -2, -2, -2, -2, -2, -2, -2, -2, 1, 1, 1, -2, -1, 0, 1, 2, 3, 4, 5, 6, 1, 2, 3, 7, 7, 7, 7, 7, 7,
           7, 7, 7, 4, 4, 4, 7, 6, 5, 4, 3, 2, 1, 0, -1, 4, 3, 2]

# 前 128 个：停机坪中间的小码用 0 到 63，柜子上的标识牌用 64 以后的
TAG36H11 = [
    0xd7e00984b, 0xdda664ca7, 0xdc4a1c821, 0xe17b470e9, 0xef91d01b1, 0xf429cdd73,
    0x05da29225, 0x1106cba43, 0x223bed79d, 0x21f51213c, 0x33eb19ca6, 0x3f76eb0f8,
    0x469a97414, 0x45dcfe0b0, 0x4a6465f72, 0x51801db96, 0x5eb946b4e, 0x68a7cc2ec,
    0x6f0ba2652, 0x78765559d, 0x87b83d129, 0x86cc4a5c5, 0x8b64df90f, 0x9c577b611,
    0xa3810f2f5, 0xaf4d75b83, 0xb59a03fef, 0xbb1096f85, 0xd1b92fc76, 0xd0dd509d2,
    0xe2cfda160, 0x2ff497c63, 0x47240671b, 0x5047a2e55, 0x635ca87c7, 0x691254166,
    0x68f43d94a, 0x6ef24bdb6, 0x8cdd8f886, 0x9de96b718, 0xaff6e5a8a, 0xbae46f029,
    0xd225b6d59, 0xdf8ba8c01, 0xe3744a22f, 0xfbb59375d, 0x18a916828, 0x22f29c1ba,
    0x286887d58, 0x41392322e, 0x75d18ecd1, 0x87c302743, 0x8c6317ba9, 0x9e40f36d7,
    0xc0e5a806a, 0xcc78cb87c, 0x12d2f2d01, 0x379f36a21, 0x6973f59ac, 0x7789ea9f4,
    0x8f1c73e84, 0x8dd287a20, 0x94a4eee4c, 0xa455379b5, 0xa9e92987d, 0xbd25cb40b,
    0xbe98d3582, 0xd3d5972b2, 0x14c53d7c7, 0x4f1796936, 0x4e71fed1a, 0x66d46fae0,
    0xa55abb933, 0xebee1acca, 0x1ad4ba6a4, 0x305b17571, 0x553611351, 0x59ca62775,
    0x7819cb6a1, 0xedb7bc9eb, 0x5b2694212, 0x72e12d185, 0xed6152e2c, 0x5bcdadbf3,
    0x78e0aa0c6, 0xc60a0b909, 0xef9a34b0d, 0x398a6621a, 0xa8a27c944, 0x4b564304e,
    0x52902b4e2, 0x857280b56, 0xa91b2c84b, 0xe91df939b, 0x1fa405f28, 0x23793ab86,
    0x68c17729f, 0x9fbf3b840, 0x36922413c, 0x4eb5f946e, 0x533fe2404, 0x63de7d35e,
    0x925eddc72, 0x99b8b3896, 0xaace4c708, 0xc22994af0, 0x8f1eae41b, 0xd95fb486c,
    0x13fb77857, 0x4fe0983a3, 0xd559bf8a9, 0xe1855d78d, 0xfec8daaad, 0x71ecb6d95,
    0xdc9e50e4c, 0xca3a4c259, 0x740d12bbf, 0xaeedd18e0, 0xb509b9c8e, 0x5232fea1c,
    0x19282d18b, 0x76c22d67b, 0x936beb34b, 0x08a5ea8dd, 0x679eadc28, 0xa08e119c5,
    0x20a6e3e24, 0x7eab9c239,
]
TAG36H11_X = [1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2,
           2, 3]
TAG36H11_Y = [1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4,
           3, 4]

CABINET_FIRST = 64      # 1 号柜子的标识牌是 64 + 1


def _draw(code, bits_x, bits_y, bits, border, total, reversed_border):
    """一格一个像素，0 是黑，255 是白"""
    image = np.zeros((total, total), np.uint8)
    white = border + (0 if reversed_border else 2)
    a = (total - white) // 2
    b = total - 1 - a
    image[a, a:b + 1] = image[b, a:b + 1] = image[a:b + 1, a] = image[a:b + 1, b] = 255
    start = (total - border) // 2
    for i in range(bits):
        if code >> (bits - i - 1) & 1:
            image[bits_y[i] + start, bits_x[i] + start] = 255
    return image


def outer_tag(number):
    """停机坪外圈的大码，10 x 10 格，中间 2 x 2 格是空的"""
    return _draw(CUSTOM48H12[number], CUSTOM48H12_X, CUSTOM48H12_Y, 48, 6, 10, True)


def small_tag(number):
    """tag36h11，10 x 10 格，最外面一圈是白边"""
    return _draw(TAG36H11[number], TAG36H11_X, TAG36H11_Y, 36, 8, 10, False)


def enlarge(image, times):
    return np.kron(image, np.ones((times, times), np.uint8))


def pad_marker(number, pixels=1000):
    """整个停机坪标识，正方形，边长大约 pixels。大码中间套着小码"""
    if not 0 <= number < len(CUSTOM48H12):
        raise ValueError(f'停机坪的编号要在 0 到 {len(CUSTOM48H12) - 1} 之间')
    cell = max(5, pixels // 10 // 5 * 5)        # 一格的像素要能被 5 整除，中间的小码才放得整齐
    image = enlarge(outer_tag(number), cell)
    image[4 * cell:6 * cell, 4 * cell:6 * cell] = enlarge(small_tag(number), cell // 5)
    return image


def cabinet_label(number, pixels=200):
    """第 number 台柜子的标识牌"""
    return enlarge(small_tag(CABINET_FIRST + number), max(1, pixels // 10))
