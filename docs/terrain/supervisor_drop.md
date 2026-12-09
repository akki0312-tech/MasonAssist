# Drop-off sensor through the safety supervisor, no no-go zones (simulation)

Same vehicle and terrain as summary.md, but commands go through the safety supervisor with its IMU tilt guard (limit 35° up to 25 kg, 20° at 50 kg; creep speed 0.1 m/s within 5° of the limit; stop at the limit). Commanded speed 0.25 m/s.

| Payload | Lane | Test | Result | Max pitch | Supervisor |
|---|---|---|---|---|---|
| 50 kg | concrete_20 | downhill | reached | 26.8° | supervisor: ok,tilt_limit; max tilt 26.7° |
| 50 kg | concrete_20 | placed | stopped | 20.4° | supervisor: tilt_limit; max tilt 20.4°; drove up +0.00 m when asked; reversed off the ramp: no |
| 50 kg | concrete_20 | climb | reached | 20.4° | supervisor: ok; max tilt 20.4° |
| 50 kg | concrete_30 | downhill | stopped | 0.4° | supervisor: drop_ahead,ok; max tilt 0.4°; stopped with its front +0.80 m before the crest |
| 50 kg | concrete_30 | placed | TIPPED | 59.8° | supervisor: tilt_limit; max tilt 59.8°; drove up -0.00 m when asked; reversed off the ramp: no |
| 50 kg | concrete_30 | climb | stopped | 22.9° | supervisor: ok,tilt_limit; max tilt 22.9°; front -0.46 m before the ramp foot |
| 50 kg | concrete_35 | downhill | stopped | 0.4° | supervisor: drop_ahead,ok; max tilt 0.4°; stopped with its front +0.70 m before the crest |
| 50 kg | concrete_35 | placed | stopped | 35.4° | supervisor: tilt_limit; max tilt 35.4°; drove up -0.00 m when asked; reversed off the ramp: no |
| 50 kg | concrete_35 | climb | stopped | 0.5° | supervisor: ok; max tilt 0.5°; front -0.12 m before the ramp foot |
| 50 kg | gravel_30 | downhill | stopped | 0.4° | supervisor: drop_ahead,ok; max tilt 0.4°; stopped with its front +0.72 m before the crest |
| 50 kg | gravel_30 | placed | stopped | 30.4° | supervisor: tilt_limit; max tilt 30.4°; drove up -0.00 m when asked; reversed off the ramp: no |
| 50 kg | gravel_30 | climb | stopped | 22.8° | supervisor: ok,tilt_limit; max tilt 22.8°; front -0.45 m before the ramp foot |
| 0 kg | concrete_30 | downhill | reached | 33.0° | supervisor: ok; max tilt 33.1° |
| 0 kg | concrete_30 | placed | reached | 30.4° | supervisor: ok; max tilt 30.4°; drove up +0.50 m when asked; reversed off the ramp: yes |
| 0 kg | concrete_30 | climb | reached | 30.4° | supervisor: ok; max tilt 30.4° |
