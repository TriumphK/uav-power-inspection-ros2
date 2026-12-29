## tune_rule
给规则法自动找一组最好的参数，和网络比的时候才公平。

```bash
ros2 run uav_rl_landing tune_rule 14 32 300     # 几轮，每轮试几组，每组几道题
```

随机试一批参数，留下考得最好的几组，在它们附近再试，反复几轮（交叉熵法）。找到的已经写成 `RuleGuidance` 的默认值，手调的那一组还留在 `RuleGuidance::hand()` 里。

换了机型、换了停机坪的大小，重新找一遍，把结果写进 `uav_core` 的 [landing_controller.hpp](../../uav_core/include/uav_core/landing_controller.hpp)。
