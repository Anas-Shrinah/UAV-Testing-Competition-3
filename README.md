
# Pseudo-Random Test Case Generator with Low-Fidelity Path Simulator 

**Authors:**  
Anas Shrinah (anas.shrinah@bristol.ac.uk), University of Bristol  
Kerstin Eder (kerstin.eder@bristol.ac.uk), University of Bristol  

---

This test case generator produces test cases for the local planner of the PX4 Avoidance software. Each test case consists of two obstacles whose properties are randomly sampled from predefined ranges. The test case generator then uses our Low-Fidelity Path Simulator to predict the minimum distance between the UAV's estimated path and the obstacles. 

If the calculated minimum distance is acceptable, the test case (i.e., the two obstacles) is sent to **Aerialist** (an unmanned aerial vehicle test bench) for actual simulation. Finally, the test case is saved if Aerialist confirms its usability.

---

### Advantages
1. **Low-Fidelity Path Simulator**: Saves time by reducing the need for high-fidelity simulations.  
2. **Effective Pseudo-Random Test Case Sampler**: Ensures valid and interesting test cases are generated.

---

### Usage
This tool uses the Aerialist standard CLI. To generate test cases, run the following command:

```bash
python3 cli.py generate case_studies/mission1.yaml 100
```

For more information, visit:  
- [Aerialist Repository](https://github.com/skhatiri/Aerialist)  
- [UAV Testing Competition Snippets](https://github.com/skhatiri/UAV-Testing-Competition/tree/master/snippets)

---

## Test Case Example  

![Test Case Example](snippets/results/01-12-19-48-10-R4 "Test Case Example")  
