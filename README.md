# Social Network Graph Analysis

## 📌 Course

Design and Analysis of Algorithms

---

## 📘 Project Title

**Social Network Graph Analysis Using Shortest Path and Dynamic Programming Algorithms**

---

## 📝 Project Description

This project analyzes a **social network dataset** by modeling users and their interactions as a weighted undirected graph. The objective is to identify **strongest connections**, compute **shortest paths**, and determine the **longest chain of influence** using classical graph algorithms.

Two major algorithmic paradigms are applied:

* **Greedy algorithms** (Dijkstra and A*) for shortest path computation
* **Dynamic Programming on Graphs** to find the longest increasing influence chain

The project emphasizes algorithm design, efficiency comparison, and practical application of heuristics in real-world graph-based problems.

This project was implemented collaboratively with **@S-hub001**.

---

## 📂 Dataset Information

The dataset represents a social network where:

* **Nodes** represent users
* **Edges** represent connections between users
* **Edge weights** represent distance (lower weight = stronger connection)

### Files Used

* **Social Network Dataset:**

  * Three columns: `User1  User2  Weight`
* **Influence Dataset:**

  * Two columns: `User  InfluenceScore`

Dataset Link:

* Social Network Dataset (provided by instructor)

---

## 🧩 Part 1: Graph-Based Shortest Path Analysis

### Objectives

* Construct an **undirected weighted graph** from the dataset
* Implement and compare:

  * **Dijkstra’s Algorithm**
  * **A* Algorithm**

### Algorithms Implemented

#### 🔹 Dijkstra’s Algorithm

* Computes shortest path from a source node to all other nodes
* Guarantees optimal solution for non-negative edge weights

#### 🔹 A* Algorithm

* Uses a heuristic to guide the search
* Heuristic function used:

  ```
  h(n) = number of direct neighbors of node n
  ```
* Total cost function:

  ```
  f(n) = g(n) + h(n)
  ```

  where:

  * `g(n)` is the actual path cost from the source
  * `h(n)` estimates remaining cost based on node connectivity

### Performance Comparison

* Execution time of both algorithms is measured
* Results are compared to evaluate efficiency and optimization benefits of A*

---

## 🔁 Part 2: Dynamic Programming on Graph (Influence Chain)

### Problem Description

Each user in the network has an **influence score**. A user can influence their direct neighbors only if their influence score is **strictly greater** than the previous user in the chain.

### Objectives

* Find the **longest increasing influence path** in the graph
* Return:

  * Maximum length of the influence chain
  * Sequence of users forming the chain

### Approach

* Dynamic Programming with graph traversal
* Memoization is used to avoid recomputation
* Influence constraints are checked during traversal

---

## 📊 Outputs

* Shortest path between selected users using:

  * Dijkstra’s Algorithm
  * A* Algorithm
* Execution time comparison
* Longest increasing influence chain:

  * Length
  * User sequence

---

## 🎯 Learning Outcomes

* Practical implementation of graph algorithms
* Understanding heuristic-based optimization (A*)
* Applying dynamic programming to graph problems
* Performance comparison of algorithmic strategies

---

## 👤 Authors

**Name:** Laiba Nasir
Collaborator: **@S-hub001**
**Course:** Design and Analysis of Algorithms

---

## ⚠️ Academic Integrity Notice

This project is developed solely for academic purposes. All algorithms, logic, and implementation are original and created in compliance with university academic integrity policies.
