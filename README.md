# LARM-constraint
its a custom constraint component i made For Ue5 cuz i was frustrated by its native physics constraint solver


### **Why Use `LarmConstraint` Over Vanilla UE5 Constraints?**

- **Auto-Balanced Zeta Damping:** Vanilla constraints use raw damping numbers—change an object's mass and your springs explode or turn to mud. `LarmConstraint` automatically scales damping to the true effective mass and inertia of both bodies.
- **Independent Compression & Rebound:** Vanilla constraints force one damping value for both directions. `LarmConstraint` lets you tune **Compression Damping** and **Rebound Damping** separately so bumps absorb smoothly without pogo-sticking.
- **Independent Per-Axis Linear Limits:** Vanilla constraints share a single linear limit across X, Y, and Z. `LarmConstraint` gives each axis its own independent limit and soft-wall stiffness.
- **Custom `[0..1]` Response Curves:** Plug in `FloatCurve`s for stiffness and damping to build progressive bump stops, leaf-spring sag, or nonlinear mounts—something vanilla constraints can't do out of the box.
- **Child Actor & Hierarchy Binding:** `Simulate Physics` detaches components at `BeginPlay`, breaking vanilla constraint hierarchies. `LarmConstraint` includes **`ParentAndGrandparent`** auto-binding and a clean **`BindComponents()`** node.
- **Always-Visible 3D Visualizer (`LARMEditor`):** See your constraint frames and limits in the viewport even when nothing is selected.
- **Built-In Presets:** Ready-to-use profiles (`FrontStrut`, `TrailingArm`, `BreakableBumper`, `SwingingSideboard`, `CabMount`) under **Project Settings → Game → LARM Constraints**.

---

### **How to Use It (3 Simple Steps)**

1. **Add the Component:**  
   Add **`LarmConstraint`** to your Actor or Blueprint (just like a `PhysicsConstraintComponent`).
2. **Pick a Profile or Tune Axes:**  
   Choose a preset under **Details → Profile**, or configure `Linear X/Y/Z` and `Twist/Swing1/Swing2` stiffness, compression/rebound damping, and curves.
3. **Bind Your Bodies:**  
   - For standard attached meshes, use **`ParentAndGrandparent`** bind mode (automatic).  
   - For `Simulate Physics` Child Actors, call **`BindComponents(ParentBody, ChildBody)`** in **`BeginPlay`**.
