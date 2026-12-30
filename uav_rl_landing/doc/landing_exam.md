## landing_exam
比一比三种降落算法：手调的规则法、自动调过参数的规则法、训练出来的网络，做同一批题。

```bash
ros2 run uav_rl_landing landing_exam $(ros2 pkg prefix --share uav_rl_landing)/policies/landing.txt 6000
```

第一个参数是网络文件，不写就只考规则法；第二个是每一类几道题，默认 4000。题目按编号生成，和训练、调参时用的不重复。打印出来的就是 [README](../README.md) 里那几张表。
