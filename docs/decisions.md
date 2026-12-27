# Decisions

The choices in this project and the reason for each one.

| Question | Options | Choice | Why |
|---|---|---|---|
| Buy a board now? | Real STM32 / software only | Software only | No shopping for now |
| What triggers braking? | TTC / needed deceleration | Needed deceleration | One limit fits all speeds |
| Brake limit | 3 to 8 m/s² | 6 m/s² | No false brakings from 4 up; margin for real radar noise |
| Camera missing | Off / warn only / normal | Warn only | One sensor alone should not start full braking |
| Sensor lost while braking | Release at once / hold | Hold without camera; without radar release after 250 ms | Danger was already confirmed, but do not brake blind |
| Which data first? | Wait for the 4 GB download / use labels on disk | Labels | 850 scenes at once, and it found 11 real problems |
| Extra check of the steering direction | With / without | Without | No fewer false brakings, but 17 % fewer vehicles found |
| Filter | Raw values / Kalman filter | Kalman filter, 2 states | Smaller distance error, small enough to explain |
| Find a frozen radar | Compare gap with closing speed / count identical values | Identical values, 5 in a row | Works at any speed, very simple, no false alarm in 850 scenes |
| Camera network | YOLO by Ultralytics / YOLOX | YOLOX-s | Apache 2.0 licence, runs without PyTorch, no training |
| Who gives distance and speed? | Average of both / radar only | Radar only | Camera distance error is 2.5 times larger |
| Target for the controller | Nearest radar object / nearest confirmed vehicle | Nearest confirmed vehicle | 12 % instead of 66 % extra targets |
| How to test with crashes? | Invented scenarios / real drives with a distracted driver | Both | Real traffic shows cases nobody thinks of, such as junctions |
| Crossing vehicles | Change the C controller / change the target search | Target search | The controller stays small, tested and unchanged |
| Oncoming vehicles | React / ignore | Ignore for now | Braking helps little, and false brakings are likely |
| Which chip? | STM32G4 / STM32H753 | STM32H753 | Best supported in the free simulator, has CAN-FD |
| Operating system? | FreeRTOS, Zephyr / none | None | One task every 10 ms; small and easy to explain |
| When is a fault stored? | At once / after 0.5 s | After 0.5 s | One lost message is no reason for a workshop visit |
| Fault codes | Codes from the standard / own numbers | Own numbers | I could not check the official list, so I do not pretend |
| Slippery road | Fixed limit / limit follows the road grip | Follows the grip, unknown changes nothing | 448 instead of 146 crashes prevented on snow; a missing value must not cause braking |
| People and bicycles | Same rules as cars / more careful rules | More careful | They are hurt more easily, and it caused no false braking in 850 scenes |
| Long calculations | Start again / save progress | Save progress, with a code fingerprint | Old and new results can never be mixed |
| Safety file | Word document / text file checked by a script | Text file with a checker | A renamed test or an old number is reported at once |
| Quality of the tests | Coverage only / coverage and bugs on purpose | Both | Full line coverage does not show whether a test would notice a mistake |
| Export for Simulink | Write a Simulink model / FMU | FMU (FMI 2.0) | No MATLAB licence needed to build and test it, and other tools can load it too |
| Blind radar: what to do? | Brake with the camera / switch off and report | Switch off and report | The camera distance is too rough to brake with it |
| Limit for one braking (time or speed) | Add a limit / leave it open | Leave it open | It would only help above about 70 km/h, and it makes real emergency stops worse. We have no data for that speed |
| Sensor fault on the robot | Switch off as in the car / stop | Stop | There is no driver who can take over |
| Structure of the robot code | Everything in the node / logic without ROS | Logic without ROS | Exact tests in milliseconds, and the node stays small |
| Page for presentations | Slides by hand / page made from the results | Page made from the results | Numbers cannot become old, and it also works as a link in an application |
| Tuning over CAN | UDS writing / XCP with an A2L file | XCP with A2L | This is what tools such as CANape use in development |
| When may a limit change? | Any time / only while standing | Only while standing | A change during an emergency braking could stop it |
| Addresses for the tool | Real memory / two small tables | Two small tables | A wrong address cannot damage the program |
| Own network: what should it learn? | Vehicles in images / vehicle or not for radar points | Radar points | Good image networks exist already. For radar points a small network may be enough, small enough to try on a chip |
| Kind of network | One point alone / PointNet with neighbours / large network | PointNet with neighbours | Neighbours carry most of the information, and 3,073 weights are enough for a trial |
| Who prepares the inputs? | Python for the training, C for the car / C for both | C for both | No difference between training and driving |
| How to test with 10 scenes? | Fixed split / leave one scene out | Leave one scene out | Two test scenes would say almost nothing |
| Smaller network for the chip | Train again with 8 bits / convert the trained one | Convert | 99.1 % same answers, so a more complicated training brings little |
| Chip and car together | Real time / step by step | Step by step | Same result on a slow and on a fast computer. Real time says nothing here, because the chip is simulated |
| Rounding of the C code | Fastest instructions / same on every computer | Same everywhere | Comparing every bit is worth more than a little speed |
| Compare chip and PC | Almost equal / every bit | Every bit | "Almost equal" needs a limit that nobody can explain |
| Crossing vehicles from the real radar? | Brake / warn / do not use | Do not use yet | 20 of 30 predicted, but 15 false brakings in 84.5 km |
| Side radars for junctions? | Add two radars / front radar only | Front radar only | In dangerous moments it already sees 93 % of the crossing vehicles, with side radars 94 % |
| Oncoming vehicles | Possible targets / ignored | Ignored, by both sensors | 12 instead of 16 % extra targets. The price: no help in a head-on crash, which this function could not prevent before either (0 of 21) |
| Larger radar network? | 7 versions compared | Keep the small one | Up to 12 times as many weights bring 0.004 more, and each costs time on the chip |
| Brake without a camera? | Radar and network may brake / warn only | Warn only | 2 false brakings in 15.5 km with the best rules |
| Where to choose rules and sizes? | Validation scenes / training scenes | Training scenes | The validation scenes stay honest for the last number |
| Weights of the network | In the repository / only local | Only local for now | They come from nuScenes data. The terms must be read before anything is shared |
| Pictures of real traffic | In the repository / only local | Only local | The page contains positions from nuScenes, and the data must not be passed on |
| How to say how sure a result is? | Count every run / draw whole scenes again | Draw scenes | Runs from one scene are almost the same case. Counting runs gives ranges that are too small |
| Follow turning and oncoming cars along their curve? | Yes / no | No | 21 more crashes prevented in training, but 0 in validation, and more warnings there. Nice training numbers are not a reason to brake |
