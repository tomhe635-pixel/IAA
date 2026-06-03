# Multi-robot Task Allocation and Path Planning with Maximum Range Constraints

Gang Xu1, Yuchen Wu1,2, Sheng Tao1, Yifan Yang1,2, Tao Liu3, Tao Huang1, Huifeng Wu4, and Yong Liu1,∗ 

Abstract— This letter presents a novel multi-robot task allocation and path planning method that considers robots’ maximum range constraints in large-sized workspaces, enabling robots to complete the assigned tasks within their range limits. Firstly, we developed a fast path planner to solve global paths efficiently. Subsequently, we propose an innovative auctionbased approach that integrates our path planner into the auction phase for reward computation while considering the robots’ range limits. This method accounts for extra obstacleavoiding travel distances rather than ideal straight-line distances, resolving the coupling between task allocation and path planning. Additionally, to avoid redundant computations during iterations, we implemented a lazy auction strategy to speed up the convergence of the task allocation. Finally, we validated the proposed method’s effectiveness and application potential through extensive simulation and real-world experiments. The implementation code for our method will be available at https://github.com/wuuya1/RangeTAP. 

Index Terms— Multi-Robot Task Allocation, Path Planning, Maximum Range Constraints 

# I. INTRODUCTION

Multi-robot task allocation and path planning are crucial technologies across various applications, such as logistics delivery [1], power grid inspection [2], autonomous exploration [3], and search and rescue operations [4]. In these scenarios, a fleet of robots must autonomously allocate tasks and navigate to designated positions to perform the assigned tasks. A key challenge is ensuring that the robots complete all tasks using the shortest possible time or distance cost while adhering to their maximum range constraints. In real-world applications, where robots often have limited endurance, it is essential to account for these constraints in large workspaces. Specifically, the distance a robot moves to perform tasks must not exceed the distance it can travel under its maximum endurance constraint. However, multirobot task allocation and path planning are known to be NP-hard problems, typically solvable with optimal solutions only in small-scale scenarios. Moreover, robots typically need to avoid environmental obstacles while executing tasks. Therefore, task allocation must consider the additional travel 

distance from obstacle avoidance behavior, further increasing the difficulty of solving task allocation and path planning. 

Several studies have considered and addressed the task allocation and path planning for multiple robots. For instance, Liu et al. [5] integrated task allocation and path planning problems, receiving the real-time in multi-robot systems with a solution approach close to optimal. However, their approach primarily aims at indoor environments, making it unsuitable for large-sized scenarios like urban delivery due to its overload computation. Camisa et al. [6] proposed a collaborative task allocation and path planning method for unmanned aerial vehicles (UAVs) and unmanned ground vehicles (UGVs). However, their work did not consider the environmental obstacles. Our previous work [7] addressed task allocation and motion planning for a fleet of robots in large-sized workspaces with dense obstacles. Nevertheless, this work overlooked the robots’ range limits, potentially leading to situations where robots fail to complete their tasks within their endurance limits. Overall, current research rarely tackles the challenge of task allocation and path planning in large-sized scenarios due to overload computation, which often requires considering robots’ maximum range limits, as seen in applications such as urban logistics, autonomous exploration, and power grid inspection. 

Integrating path planning with task allocation methods is an intuitive solution, where obstacle-avoidance paths from a path planner are employed instead of ideal straight-line paths during task allocation. However, this integration significantly increases the computational complexity of task allocation algorithms, compromising the real-time performance of the multi-robot systems. This challenge arises primarily from the substantial computation time required to solve obstacle avoidance paths using existing global path planners, including search-based methods [8], [9], sample-based methods [10], [11], and learning-based methods [12], [13]. Despite widespread use or focus, these methods are computationally expensive, especially in large-sized maps. 

To address these issues, we developed a fast path planner based on our previous work [7], which ensures that paths are close to the shortest possible. In addition, it is noteworthy that auction-based methods, like [14]–[16], are commonly employed for task allocation problems due to their efficiency. Therefore, we incorporate the proposed path planner into the auction-based approach [7]. To speed up the process of task allocation solutions, we further introduced a lazy auction strategy to accelerate the convergence of task allocation algorithms while accounting for the robots’ endurance limitations. Finally, we introduce RangeTAP, a novel multirobot task allocation and path planning method under robots’ maximum range constraints. Extensive simulation and realworld experiments validated the proposed pipeline’s effectiveness and practicality. 

The main contributions are summarized as follows: 

• We developed a fast global path planner for largesized maps. Comparisons demonstrated that our planner achieves paths comparable in length to those obtained by the state-of-the-art method while offering approximately an order of magnitude improvement. 

• We introduced a lazy auction strategy to speed up the task allocation without compromising the quality of the solutions. Meanwhile, we consider the robots’ maximum endurance constraints in task assignment, ensuring robots can complete the assigned tasks within their limited endurance. 

• By integrating the proposed path planner into the task allocation, we proposed a novel method, RangeTAP, to address task allocation and path planning under robots’ maximum range constraints. This approach effectively resolves the coupling issue between task allocation and path planning. Finally, we validated the proposed pipeline by extensive simulations and real-world experiments. 

# II. RELATED WORK

Multi-robot task allocation methods can be categorized into centralized and decentralized sets, with heuristic-based and auction-based methods being the most prominent in these two categories. In centralized methods, the heuristic methods [17], [18] can simplify complex problems and have higher search efficiency. In contrast, the auction-based methods [19], [20] enhance the flexibility and efficiency of task assignment through their dynamic decision-making capability and optimized resource allocation mechanism. However, centralized methods are often impractical for scenarios involving enormous robots due to their high computational complexity. On the other hand, although decentralized methods may not guarantee optimal solutions, their ability to substantially reduce computational complexity highlights their practicality. Among them, the most representative is the auction-based method, like [14]–[16], which dynamically iterates the allocation results based on the rewards, significantly reducing the computation time. Recently, the decentralized algorithm proposed in [21] has significantly improved the solution quality and computation time by introducing ADMM (Alternating Direction Method of Multipliers) [22]. However, the works above primarily focus on task allocation. In practice, robots must navigate around obstacles to perform their tasks, which introduces additional travel distances from collision avoidance and affects the quality of task allocation solutions. Therefore, the path planning problem in multi-robot task allocation, a crucial and urgent issue, still needs to be addressed. 

Fortunately, many studies have focused on solving task allocation and path planning problems for multiple robots. For instance, Turpin et al. [23] introduced a concurrent task allocation and trajectory planning method that enables robots to combine time-optimized trajectories and speed adjustments. Nawaz et al. [24] explored the application of Markov Decision Processes (MDP) for addressing the unified problem of task allocation and path planning in underwater environments. The work [25] segmented tasks into groups and utilized conflict-based minimum cost flow algorithms and answer set programming for unified path planning and target allocation. The approach proposed in [26] tackled task allocation and path planning issues by combining the advanced SMT solver [27] and the improved Conflict-Based Search (CBS) algorithm [28]. Furthermore, Okumura et al. [29] utilized suboptimal algorithms by initializing with an arbitrary target assignment and iteratively applying one-step path planning with target swapping to improve solution efficiency. Despite these advances, ensuring real-time performance for multi-robot systems in large-scale workspaces with rich obstacles remains challenging. The methods proposed in [30], [31] are suitable for solving multi-robot task allocation and path planning in large-scale maps. However, they do not consider environmental obstacles and assume that robots have unlimited endurance, which is unrealistic in practical applications. In our previous work [7], although we addressed the issue of obstacles in largescale environments, we overlooked the coupling of multirobot task allocation and path planning and also assumed that robots have unlimited endurance. 

Unlike the methods above, the proposed method in this letter addressed the multi-robot task allocation and path planning in large-sized workspaces while considering the robots’ maximum range constraints. It ensures that robots can complete their assigned tasks within maximum persistence limits, making the approach more practical than existing methods. 

# III. PROBLEM FORMULATION

Let $\mathcal { R } ~ = ~ \{ 1 , 2 , \dotsc , i , \dotsc , m \}$ denote the set of robot indices, where m is the number of robots. Each robot must travel to assigned task positions for task performing, with the constraint that each robot can execute at most $L _ { i }$ tasks and cannot exceed its maximum allowable endurance distance $D _ { m a x } ^ { i } \left( i \in \mathcal { R } \right)$ . Simultaneously, let $\mathcal { T } = \{ 1 , 2 , \dots , j , \dots , n \}$ represent the set of task indices, with n being the total number of tasks. Let $\lambda _ { l }$ indicate the travel distance discount factor, primarily to ensure the monotonic decrease of the objective function. In this paper, $\lambda _ { l }$ is set empirically as 0.95. The objective function indicates the total reward value $f _ { i } ( \mathcal { T } _ { i } )$ for robot i visiting the tasks in set $\mathcal { T } _ { i } ,$ , which can be expressed as 

$$
f _ {i} (\mathcal {T} _ {i}) = \sum_ {j = 1} ^ {| \mathcal {T} _ {i} |} \lambda_ {l} ^ {d (\mathcal {P} _ {i} ^ {j})}, \tag {1}
$$

where $| \cdot |$ denotes the number of elements in a set, $\mathcal { T } _ { i } \subseteq \mathcal { T }$ is the ordered set of tasks allocated to robot $i , \mathcal { P } _ { i }$ is the path required for robot i to visit all tasks in $\mathcal { T } _ { i } , \mathcal { P } _ { i } ^ { j }$ is the sub-path in $\mathcal { P } _ { i }$ from the position of robot i to the position of task $j ,$ and $d ( \mathcal { P } _ { i } ^ { j } )$ is the length of the sub-path $\mathcal { P } _ { i }$ . Note that the ordered set $\mathcal { T } _ { i }$ indicates that robot i performs the task in $\mathcal { T } _ { i }$ in ascending order of the task indices. 

In the task allocation process for robot i, the marginal reward $\omega _ { i } ( k )$ assigning an unallocated task k to the robot i can be defined as 

$$
\omega_ {i} (k) = f _ {i} (\mathcal {T} _ {i} \cup \{k \}) - f _ {i} (\mathcal {T} _ {i}), \forall k \in \mathcal {T}, k \notin \mathcal {T} _ {i}. \tag {2}
$$

By combining Eq. (1) with Eq. (2), the marginal return $\omega _ { i } ( k )$ can be derived as 

$$
\omega_ {i} (k) = \sum_ {j = 1} ^ {| \mathcal {T} _ {i} \cup \{k \} |} \lambda_ {l} ^ {d (\mathcal {P} _ {i} ^ {j})} - \sum_ {j = 1} ^ {| \mathcal {T} _ {i} |} \lambda_ {l} ^ {d (\mathcal {P} _ {i} ^ {j})}, \forall k \in \mathcal {T}, k \notin \mathcal {T} _ {i}. \tag {3}
$$

Note that $\omega _ { i } ( k )$ ensures that the objective function is submodular, possessing the critical property of diminishing marginal gains. Specifically, the marginal reward $\omega _ { i } ( k )$ for adding a task k will not increase as the number of allocated tasks grows. This property of diminishing marginal returns is crucial as it guarantees the algorithm’s convergence, as noted in [14]. 

Finally, the overall objective function for maximizing the marginal reward across all robots in task allocation can be formulated as 

$$
\max \sum_ {i = 1} ^ {| \mathcal {R} |} \left(\sum_ {j = 1} ^ {| \mathcal {T} _ {i} |} \lambda_ {l} ^ {d (\mathcal {P} _ {i} ^ {j})}\right)
$$

$\mathrm { s . t . } \quad | { \mathcal { T } } _ { i } | \leq L _ { i } , \quad \forall i \in { \mathcal { R } }$ (4) 

$$
\sum_ {i = 1} ^ {| \mathcal {R} |} (x _ {i j}) = 1, \quad \forall j \in \mathcal {T}
$$

$$
d (\mathcal {P} _ {i}) \leq D _ {\max} ^ {i}, \quad \forall i \in \mathcal {R},
$$

where $x _ { i j }$ is a binary variable equal to 1 if task j is assigned to the robot i, and 0 otherwise. The constraints are as follows: 1) the number of tasks allocated to robot i must not exceed its maximum task capacity $L _ { i } ; 2 )$ each task j can be assigned to only one robot, though a robot may be assigned multiple tasks; and 3) the total distance traveled by each robot during task execution must not exceed its maximum range distance $D _ { m a x } ^ { i }$ . Note that we assume ideal communication among all robots and that they are aware of each other’s positions as well as the positions of all tasks. 

# IV. METHODOLOGY

# A. Fast Path Planning

This part presents our proposed fast path planner, which, unlike traditional search-based methods [8], [9], does not require a grid map. It enables direct executing path planning in continuous workspaces and is suitable for deployment across maps of various sizes. Our previous work [7] introduced a lightweight path generation approach using a Guidance Point Strategy (GOS). However, this method is prone to myopic decision-making, potentially leading to local optima. The proposed path planner builds upon the guidance point concept and addresses its limitations. 

![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/0d3d2bfea3d369edb5b379b24704e1a142e9f448aa43443f06fbd4b262c469af.jpg)



Fig. 1. The geometric illustration of the proposed path planner, where $\mathbf { p } _ { g ^ { * } }$ represents the optimal global guidance point obtained in the *th iteration.


We first introduce the notations used subsequently. Let the robot’s starting and ending points be $\mathbf { p } _ { s }$ and $\mathbf { p } _ { e } ,$ , respectively. Let $\lambda ( \mathbf { p } _ { 1 } , \mathbf { p } _ { 2 } )$ represent a directed segment in Euclidean space, where $\mathbf { p } _ { 1 }$ and $\mathbf { p } _ { 2 }$ are the segment’s starting and ending points, respectively, directed from $\mathbf { p } _ { 1 }$ to $\mathbf { p } _ { 2 } .$ . Let the current searched path node be p, with its corresponding guidance point being $\mathbf { p } _ { g } .$ . Note that at the first iteration, $\mathrm { ~ \bf ~ p ~ } = \mathrm { ~ \bf ~ p ~ } _ { s } $ , and $\mathbf { p } _ { g } = \mathbf { p } _ { e }$ . To simplify, we regard the robot as a disc with r radius. Let set $O$ indicate all environmental obstacles inflated according to the robot’s radius $r .$ Note that each inflated obstacle can be approximated by a polygon, allowing us to use polygons to represent various shaped obstacles in the environment, including both convex and concave ones. Additionally, if two inflated obstacles overlap, a polygon can enclose them, treating them as a whole obstacle. It ensures that there is always a traversable path between each inflated obstacle for the robot, guaranteeing the completeness of the algorithm’s solution. In each iteration, let $\mathbf { p } _ { q } ^ { o p t }$ be the optimal global guidance point, and define $O _ { i n } \ ( O _ { i n } \subseteq O )$ as the set of all obstacles in the environment that intersect with the segment ${ \cal L } = \lambda ( { \bf p } , { \bf p } _ { g } )$ . 

Next, we explain how to obtain the optimal global guidance point $\mathbf { p } _ { g } ^ { o p t }$ in each iteration. According to computational geometry, the optimal global guidance point must be among the vertices of the inflated obstacles as long as an obstacleavoiding global path exists. Assuming N obstacles in O $\{ o _ { i n } ^ { 0 } , o _ { i n } ^ { 1 } , \ldots , o _ { i n } ^ { \tilde { N } - 1 } , \}$ L in. Let $V _ { o _ { i n } } ^ { i } ~ = ~ \{ { \bf p } _ { 0 } ^ { i } , { \bf p } _ { 1 } ^ { i } , \ldots , { \bf p } _ { k - 1 } ^ { i } \}$ $O _ { i n } =$ the convex vertices set of intersecting obstacle $o _ { i n } ^ { i } .$ , where $o _ { i n } ^ { i } \in O _ { i n }$ and $k$ is the number of convex vertices of $o _ { i n } ^ { i } .$ Meanwhile, we define another set $V _ { s u b o p t } ^ { i }$ of convex vertices as 

$$
V _ {\text { subopt }} ^ {i} = \left\{\mathbf {p} _ {j} ^ {i} \mid \lambda (\mathbf {p}, \mathbf {p} _ {j} ^ {i}) \cap o _ {\text { in }} ^ {i} = \emptyset \right\}, \mathbf {p} _ {j} ^ {i} \in V _ {o _ {i n}} ^ {i}, \tag {5}
$$

where the segment $\lambda ( \mathbf { p } , \mathbf { p } _ { j } ^ { i } )$ formed by any vertex $\mathbf { p } _ { j } ^ { i }$ in 

$V _ { \mathrm { s u b o p t } } ^ { i }$ and the current searched path node p does not intersect with obstacle $o _ { i n } ^ { i }$ . Further, let pil and $ { \mathbf { p } } _ { r } ^ { i }$ to represent the leftmost and rightmost vertices in $\dot { V _ { \mathrm { s u b o p t } } ^ { i } }$ along the direction of segment $L ,$ respectively. We then define the optimal convex vertices set $V _ { \mathrm { o p t } } ^ { i }$ as 

$$
V _ {\text { opt }} ^ {i} = \left\{\mathbf {p} _ {v} \mid \lambda (\mathbf {p}, \mathbf {p} _ {v}) \cap o _ {\text { in }} ^ {i} = \emptyset , \lambda \left(\mathbf {p} _ {v}, \mathbf {p} _ {g}\right) \cap o _ {\text { in }} ^ {i} = \emptyset \right\}, \tag {6}
$$

where $\mathbf { p } _ { v } \in \{ \mathbf { p } _ { l } ^ { i } , \mathbf { p } _ { r } ^ { i } \}$ , and both the segment $\lambda ( \mathbf { p } , \mathbf { p } _ { v } )$ and $\lambda ( \mathbf { p } _ { v } , \mathbf { p } _ { g } )$ do not intersect with obstacle $o _ { i n } ^ { i } .$ . As illustrated in Fig. 1, two obstacles intersect with segment L in the first iteration. Here, $N \ = \ 2 , \ \mathbf { p } \ = \ \mathbf { p } _ { s } , \ \mathbf { p } _ { g } \ = \ \mathbf { p } _ { e } ,$ and ${ \cal L } ~ = ~ \lambda ( { \bf p } _ { s } , { \bf p } _ { e } )$ . Taking the intersecting obstacle orresponding , and the left $V _ { o _ { i n } } ^ { 1 } \ = \ \left\{ { \bf p } _ { 0 } ^ { 1 } , { \bf p } _ { 1 } ^ { 1 } , { \bf p } _ { 2 } ^ { 1 } , { \bf p } _ { 3 } ^ { 1 } \right\}$ $O _ { \mathrm { i n } } ^ { 1 }$ as $V _ { \mathrm { s u b o p t } } ^ { 1 } = \{ { \bf p } _ { 0 } ^ { 1 } , { \bf p } _ { 3 } ^ { 1 } \}$ along L being $\mathbf { p } _ { l } ^ { 1 } ~ = ~ \mathbf { p } _ { 3 } ^ { 1 }$ and $\begin{array} { r l r } {  { \mathbf { p } } _ { r } ^ { 1 } } & { { } = } & {  { \mathbf { p } } _ { 0 } ^ { 1 } , } \end{array}$ , respectively. Meanwhile, according to Eq. (6), $V _ { \mathrm { o p t } } ^ { 1 } = \emptyset$ for the intersecting obstacle $O _ { \mathrm { i n } } ^ { 1 }$ . 

Thus, we can derive the formulation for the candidate guidance point $\mathbf { p } _ { g } ^ { i }$ corresponding to the intersecting obstacle $O _ { \mathrm { i n } } ^ { i }$ as follows: 

$$
\mathbf {p} _ {g} ^ {i} = \left\{ \begin{array}{l l} \underset {\mathbf {p} ^ {\prime} \in V _ {\text { opt }} ^ {i}} {\arg \min} d \left(\mathbf {p} ^ {\prime}, L\right), & \text { if } V _ {\text { opt }} ^ {i} \neq \emptyset , \\ \underset {\mathbf {p} ^ {\prime} \in \left\{\mathbf {p} _ {l} ^ {i}, \mathbf {p} _ {r} ^ {i} \right\}} {\arg \min} d \left(\mathbf {p} ^ {\prime}, L\right), & \text { otherwise }, \end{array} \right. \tag {7}
$$

where $d ( \mathbf { p } ^ { \prime } , L )$ represents the distance from vertex $\mathbf { p ^ { \prime } }$ to segment L. Then, let P be the set of potential optimal global guidance points for all intersecting obstacles, i.e., P = { p 0g , p 1g , . . . , p Ng $\mathbf { \bar { \nabla } } P = \{ \mathbf { \bar { p _ { g } ^ { 0 } } } , \mathbf { p } _ { g } ^ { 1 } , \dots , \mathbf { \bar { p } } _ { g } ^ { N - 1 } \}$ . Subsequently, we can deduce the formulation for the optimal global guidance point $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ as 

$$
\mathbf {p} _ {g} ^ {\text { opt }} = \arg \max d (\mathbf {p} ^ {\prime \prime}, L), \quad \mathbf {p} ^ {\prime \prime} \in P, \tag {8}
$$

where $d ( \mathbf { p } ^ { \prime \prime } , L )$ denotes the distance from vertex $\mathbf { p } ^ { \prime \prime }$ to segment L. As shown in Fig. 1, during the first iteration, the candidate guidance points corresponding to the intersecting obstacles $o _ { \mathrm { i n } } ^ { 0 }$ and $O _ { \mathrm { i n } } ^ { 1 }$ are $\mathbf { p } _ { g } ^ { 0 } = \mathbf { p } _ { 7 } ^ { 0 }$ and ${ \mathbf p } _ { g } ^ { 1 } = { \mathbf p } _ { 3 } ^ { 1 }$ , respectively, as determined by Eq. (7). At the same time, based on Eq. (8), the optimal global guidance point $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ is $\mathbf { p } _ { 0 } ^ { 7 }$ . 

Finally, we summarize the proposed global path planning algorithm into Algorithm 1. In the first iteration, the robot’s current path node p and the guidance point ${ \bf p } _ { g }$ are its starting point $\mathbf { p } _ { s }$ and ending point $\mathbf { p } _ { e } .$ , respectively. Simultaneously, the ps is added to its global path P ath, and the segment L is defined as ${ \cal L } = \lambda ( { \bf p } , { \bf p } _ { g } )$ . Then, all inflated obstacles intersecting with segment L are identified from the set O (see lines 1-3 in Algorithm 1). After each iteration yields the optimal global guidance point $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ , we add $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ to the P ath if segment $\lambda ( \mathbf { p } , \mathbf { p } _ { g } ^ { \mathrm { o p t } } )$ does not intersect with any obstacles from the set O. At the same time, we also update the current 9-14 in Algorithm 1). If segment path node p, the guidance point $\mathbf { p } _ { g } .$ $\lambda ( \mathbf { p } , \mathbf { p } _ { g } ^ { \mathrm { { o p t } } } )$ , and segment L (see lines intersects with any obstacles in set $O ,$ the guidance point $\mathbf { p } _ { g }$ and segment L will be updated by $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ (see line 16 in Algorithm 1). This process is repeated until $\mathbf { p } _ { g } ^ { \mathrm { o p t } }$ is the robot’s endpoint $\mathbf { p } _ { e }$ or ${ \bf p } _ { g }$ does not exist. 

Complexity Analysis: As summarized in Algorithm 1, the Global-GOS planner’s computational time complexity primarily arises from searching the guidance point and performing intersection checks. According to the implementation details, the computational complexity of the guidance point search is approximate as $O ( n )$ in the worst case, where n is the total number of vertices of all polygonal obstacles in the environment. Intersection checks are implemented by determining whether line segments intersect, so the computational complexity is also $O ( n )$ in the worst case. Consequently, in the worst case, the computational complexity for each iteration of the proposed path planner remains approximate as $O ( n )$ . Assuming k iterations, the computational complexity for the planner to find a global path is $O ( k \times n )$ . For traditional search-based methods like $\mathbf { A } ^ { * }$ [8] and JPS [9], their computational complexity in the worst case is $O ( e + v \log v )$ , where e is the number of edges connecting adjacent grid cells, and v is the number of grid cells. In large-sized workspaces, the number of grid cells far exceeds the number of obstacle vertices, resulting in $O ( k \times n )$ $\ll \ : O ( e \mathrm { ~ + ~ } v \log v )$ . Based on the above analysis, the path planner proposed in this letter is significantly more efficient than traditional search-based methods in large workspaces. 


Algorithm 1 Global Guidance Point Strategy (Global-GOS)


Input: $p_{s}$ , $p_{e}$ , r, O
Output: The global path Path of robot
1: $p \leftarrow p_{s}$ , $p_{g} \leftarrow p_{e}$ 2: Path $\leftarrow$ Path $\cup \{p_{s}\}$ , $L \leftarrow \lambda(p, p_{g})$ 3: $O_{in} \leftarrow CheckIntersect(L, O)$ 4: while do
5: $p_{g}^{opt} \leftarrow$ Compute the $p_{g}^{opt}$ with Eq. (8)
6: if $p_{g}^{opt}$ does not exist then
7: return $\emptyset$ 8: end if
9: if CheckIntersect( $\lambda(p, p_{g}^{opt})$ , O) is $\emptyset$ then
10: Path $\leftarrow$ Path $\cup \{p_{g}^{opt}\}$ 11: if $p_{g}^{opt} == p_{e}$ then
12: return Path
13: end if
14: $p \leftarrow p_{g}^{opt}$ , $p_{g} \leftarrow p_{e}$ , $L \leftarrow \lambda(p, p_{g})$ 15: else
16: $p_{g} \leftarrow p_{g}^{opt}$ , $L \leftarrow \lambda(p, p_{g})$ 17: end if
18: $O_{in} \leftarrow CheckIntersect(L, O)$ 19: end while 

# B. Task Allocation Incorporated Path Planning

This part presents the proposed auction-based method, RangeTAP, for task assignment that incorporates path planning and accounts for the robots’ maximum range limits. Traditional auction-based methods typically involve two key phases: the auction phase and the consensus phase. However, these methods generally exploit the ideal straight-line path length for the bids during the auction phase, neglecting the extra travel distance required for obstacle avoidance. It could lead to situations where robots cannot reach their assigned task positions due to limited endurance capabilities. Building on our previous work [7], we integrate the proposed Global-GOS planner into the auction phase to obtain the obstacleavoidance path lengths and ensure assigned tasks are within the robots’ endurance limits. Furthermore, we propose a novel lazy auction strategy to speed up the convergence of task allocation by recalculating bids only if they differ from the previous iteration. Therefore, the contribution of task assignment primarily focuses on the auction phase, while the implementation of the consensus phase remains consistent with our previous work [7]. We describe the implementation details of the auction phase in the Algorithm 2. Readers can refer to [7] for details on the consensus phase. 

The notations used subsequently are consistent with those in Section III. In addition, let pi represent the initial position of robot i, and $\omega _ { c u r } ^ { i }$ denotes the current reward value for robot i in task allocation, calculated through Eq. (1). Let $\sigma _ { c u r } ^ { i }$ be the travel tance required for robot i to visit $\mathcal { T } _ { i } .$ marginal reward for assigning task j to robot i is denoted as $\omega _ { i j }$ . Notably, the marginal reward $\omega _ { i j }$ is the bid that robot i places for each unallocated task $j .$ In Algorithm 2, the function $U p d a t e T A ( \mathcal { T } _ { i } )$ is used to monitor whether a new task has been added to $\mathcal { T } _ { i } .$ . The function UpdatePath(Ti) is responsible for obtaining the obstacle-avoidance path for robot i to visit the tasks in $\mathcal { T } _ { i }$ in sequence. The $d ( \mathcal { P } _ { i } )$ as well as d(P ath) are used to get the corresponding path length. The function Global-GOS is our proposed path planner, with implementation details shown in Algorithm 1. The notation p(∗) represents the position of task ∗. 

We first describe the proposed lazy auction strategy. In each iteration, we determine whether robot i needs to recalculate the marginal reward $\omega _ { i j }$ through the following two rules: 1) If robot i has not allocated a new task, its marginal reward $\omega _ { i j }$ for all unallocated tasks j remains unchanged, and there is no need to recalculate. 2) If robot i is assigned a new task, the marginal reward $\omega _ { i j }$ for all unallocated tasks j should be recalculated. When robot i is assigned a new task, the corresponding increase in path length is added to $\sigma _ { c u r } ^ { i } .$ and the corresponding increase in reward is added to the current reward $\omega _ { c u r } ^ { i }$ . These steps are illustrated in lines 1-3 of Algorithm 2. Then, we substitute $\omega _ { c u r } ^ { i }$ into Eq. (3) to recalculat $\omega _ { i j }$ . Since the latter part $\sum _ { j = 1 } ^ { | \mathcal { T } _ { i } | } \lambda _ { l } ^ { d ( \mathcal { P } _ { i } ^ { j } ) }$ of Eq. (3) always equals $\omega _ { c u r } ^ { i }$ in each calculation, it only needs to be updated once whenever robot i is assigned a new task. It reduces the computational load during the auction phase, thereby accelerating the convergence of the task allocation process. 

On the other hand, unlike traditional auction phases, our method does not use the ideal straight-line distance to calculate the marginal reward $\omega _ { i j }$ . Instead, we use the proposed Global-GOS planner to compute the obstacle-avoidance path length required to assign task j to robot i. This length is then substituted into Eq. (3) to calculate the marginal reward $\omega _ { i j }$ . By considering the extra travel distance required for obstacle avoidance, we can more accurately predict whether the travel distance needed for the robot to complete its tasks will exceed its maximum endurance distance. If assigning task $j$ to robot i would cause the robot’s travel distance to exceed its maximum endurance distance, the corresponding marginal reward $\omega _ { i j }$ is set to sufficiently small but greater than zero. It ensures that the robot can complete its assigned tasks within its maximum range limit. The above process is presented in lines 6-14 of Algorithm 2. 

Analysis: According to the implementation details, the proposed improvement does not increase computational complexity, and the algorithm’s optimal approximation guarantee remains consistent with our previous method [7]. In the worst case, the approximation guarantee is 50% for monotone submodular objective functions, and the computational complexity is $O ( m \times n )$ , where $n = | \mathcal { T } |$ is the number of tasks and $m = | \mathcal { R } | \times | \mathcal { T } |$ is the number of task-robot pairs. Readers can refer to [7] for related details. 


Algorithm 2 Lazy-Based Auctions in RangeTAP


Input: $j, \omega_{cur}^{i}, \sigma_{cur}^{i}, T_{i}, D_{max}^{i}, P_{i}, p_{i}, r, O$ Output: The marginal reward $\omega_{ij}$ of robot i for task j

1: if UpdateTA( $T_{i}$ ) then

2: $\omega_{cur}^{i} \leftarrow$ Compute the $\omega_{cur}^{i}$ with Eq. (1)

3: $P_{i} \leftarrow$ UpdatePath( $T_{i}$ ), $\sigma_{cur}^{i} \leftarrow d(P_{i})$ 4: end if

5: $dist_{temp} \leftarrow \sigma_{cur}^{i}$ 6: if $T_{i}$ is $\emptyset$ then

7: Path $\leftarrow$ Global-GOS( $p_{i}, p(j), r, O$ )

8: else

9: Path $\leftarrow$ Global-GOS( $p(T_{i}[-1]), p(j), r, O)$ )

10: end if

11: $dist_{temp} \leftarrow \sigma_{cur}^{i} + d(Path)$ 12: $\omega_{ij} \leftarrow (\omega_{cur}^{i} + \lambda_{l}^{dist_{temp}}) - \omega_{cur}^{i}$ 13: if $dist_{temp} + d(Path) > D_{max}^{i}$ then

14: $\omega_{i} \leftarrow 0.001$ 15: end if

16: return $\omega_{ij}$ 

# V. EXPERIMENTS

In this section, we show the effectiveness of the proposed algorithm through extensive simulations and a real-world experiment. All code is implemented with Python and executed on a 3.2GHz AMD Ryzen 7 7735H Lenovo laptop with 16GB of RAM and RTX 4060 GPU. 

# A. Ablation Studies


TABLE I COMPARED FOR PATH PLANNER: Avg.Time (s), Length (m)


<table><tr><td>Map Sizes</td><td>Metrics</td><td>A*</td><td>Neural A*</td><td>JPS</td><td>Ours</td></tr><tr><td>Small(32×32)</td><td>Avg.TimeLength</td><td>0.11240.7</td><td>0.02541.8</td><td>0.00540.4</td><td>0.00537.3</td></tr><tr><td>Medium(256×256)</td><td>Avg.TimeLength</td><td>5.197284.1</td><td>0.222343.4</td><td>0.162284.1</td><td>0.029278.2</td></tr><tr><td>Large(6000×4000)</td><td>Avg.TimeLength</td><td>11.0517413.9</td><td>-</td><td>4.1477413.9</td><td>0.0417207.6</td></tr></table>

![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/6416d391d88f998dbb284789b458f64a4ea1d94df564c11e547f9f5c96333bc6.jpg)



(a) 32 m × 32 m


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/76060aa8288e383de83e86b14c9aa7a627e6bc85326257021bfc9f622d068866.jpg)



(b) 256 m × 256 m


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/4259db71b98de4cb0772351c9cb2c2ed10ee0ee4c4757c17f220a49e81b6c809.jpg)



(c) 6000 m × 4000 m



Fig. 2. The results of comparisons in path planning. (a) The small-siezd map. (b) The medium-siezd map. (c) The large-siezd map.


We first compare the proposed Global-GOS planner with three other planners—A* [8], Neural A* [13], and JPS [9]—on maps of three sizes, specifically $\mathrm { 3 2 m ~ \times ~ 3 2 m }$ , 256 m × 256 m, and 6000 m × 4000 m, to demonstrate our planner’s efficiency. It is important to note that our planner does not require a grid map for path planning; instead, it treats obstacle regions as polygon-enclosed obstacles. In contrast, the other three algorithms require a grid map in path planning. Each experiment is repeated five times on each map, and the average computation time is recorded to evaluate the performance of the four planners. The results are shown in Fig. 2 and Table I, in which the Avg. Time and Length represent the average computation time for path planning and the path length, respectively. Fig. 2 shows that the paths generated by our planner have fewer path nodes than those of the other three planners and are relatively smoother. From Table I, it is evident that our planner outperforms the other planners in terms of average computation time and path length, especially in the large-sized map, where the average computation time is more than 100 times faster than that of the JPS, which is the best-performing among the rest of planners. Note that Neural $\mathbf { A } ^ { * }$ cannot successfully be trained on the large-sized map (6000 m × 4000 m) due to the excessive number of grids, leading to path planning failure. The experiments demonstrate that our planner is highly effective for quickly predicting the obstacle-avoidance path length in task allocation, ensuring that tasks assigned to robots fall within their maximum range. In addition, the results also show that our planner is promising in ensuring the real-time of robotic systems in large-sized maps. 

# B. Simulation and Real-world Experiments

In real-world applications, such as autonomous exploration and logistics delivery, task allocation must consider the robots’ maximum range constraints to ensure they complete their assigned tasks within their range limits. Additionally, robots must return to a designated area after completing their tasks. To simulate such scenarios, we randomly deployed 18 task areas and 7 robots in a small, crowded workspace with $6 . 8 \mathrm { m } \times 6 . 6 \mathrm { m }$ , as shown in Fig. 3. We then conducted both simulation and real-world experiments to validate the superiority of the proposed RangeTAP for task allocation and path planning with the robots’ maximum range limits. Meanwhile, a task area is believed to be successfully visited when the distance between a robot’s position and its task position is less than its radius. The dynamic collision avoidance module uses the improved ORCA algorithm in our previous work [7]. 

![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/a95fcd3150c20664610e6cfa907cab0a00f20eb188a5cce67469b87a494d35ee.jpg)



(a)


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/e49fb86cf6040b30a63d6aa6b045760ed7557af41f8ca45f452206cdffa33fda.jpg)


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/197bbceaf84e65ed884b9f14f82c9e656ca7c823611b500c6e76a310f70411d8.jpg)


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/31fdc56184e0023d1a937df02fa0637878043e100185c82287815536b8c2b57a.jpg)



Fig. 3. Experimental results for task allocation and path planning considering robots’ maximum range limits: (a) Trajectories of all robots with the proposed RangeTAP. (b) The maximum remaining range for each robot under the proposed RangeTAP. (c) Trajectories of all robots with the LRGO. (d) The maximum remaining range for each robot under the LRGO.


We first conduct simulations to compare the proposed RangeTAP with our previous pipeline LRGO [7]. Here, we selected the Ackermann model unmanned ground vehicles for the experiments. The parameters of the vehicles are set as follows: the radius is 0.18 m, maximum speed is $0 . 1 2 m / s$ , minimum speed is $0 . 0 5 m / s$ , minimum turning radius is 0.45 m, and maximum task capacity is 10. Considering the workspace size, the maximum endurance distance of three vehicles is set as 23.1 m, while the rest of the four is set as 14.7 m. Finally, the results of the comparisons are shown in Fig. 3. By observing Fig. 3(a) and (b), it can be found that all robots successfully visit their task area and return to their starting positions by using our RangeTAP. However, when using the LRGO, as shown in Fig. 3(c) and (d), robot 4’s remaining range drops to 0 m, causing it to stop midway and block robot 0 from proceeding. This occurs because the LRGO does not account for the robots’ maximum range constraints during task allocation, leading to task 16 being assigned to robot 4, which exceeded its maximum range. 

![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/96ed868a4d09cdf5881bd6fbcf4b2a6f10e396f85f9724119900a1ca37d22007.jpg)


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/e1f3df1ce1648573e682ca579af3d3175b7b33b37b22bbeb237900aa0eb23a0b.jpg)



Fig. 4. The results of real-world experiment with our proposed RangeTAP: (a) The trajectories of 7 robots visiting 18 task areas. (b) Each robot’s maximum remaining range after completing tasks and returning to their respective starting positions. More details can be found in the attached video at https://youtu.be/RY3WLkE3kZs.


To further validate the practicality of our proposed pipeline in the real world, we conducted real-world experiment based on the above simulations. All experimental settings are the same as those in the above simulations. Regarding hardware, each robot’s computing platform is the NVIDIA Jetson Nano, and we additionally equipped them with Livox Mid360 LiDAR. Meanwhile, we select the Point LIO [32] algorithm as the localization module. Notably, since the LRGO method failed to ensure that each robot successfully returned to its starting position in the above simulations, we only conducted the real-world experiment using our RangeTAP. Fig. 4 shows the experimental results. Specifically, Fig. 4(a) shows the trajectories of 7 robots visiting 18 task areas. Fig. 4(b) shows each robot’s maximum remaining range. As shown in Fig. 4, all robots successfully visited their assigned task areas and returned to their starting positions. Additionally, as observed in Fig. 4(b), each robot still has some remaining range after returning to its starting position. The real-world experiment shows the practicality of the RangeTAP for task allocation and path planning with robots’ maximum range constraints. 

# C. Evaluations in Large-scale Scenarios

This part evaluates the performances of the proposed RangeTAP in the large-sized workspace, as presented in Fig. 2(c). We compare the RangeTAP with the DSTA algorithm [15], LSTA algorithm [16], and the LRCA algorithm proposed in [7]. Evaluation metrics include the average computation time for all robots to solve task allocation and the average total travel distance required for robots to complete all tasks. For fairness, the other three methods introduced the proposed Global-GOS planner to obtain the obstacle avoidance path length. In the experiments, there were 100 robots and 200 to 500 tasks, and 20 tasks incremented each group test. Each group experiment was repeated ten times for the average computation time and the total travel distance. The positions of all robots and tasks are randomly distributed in the robots’ starting area and the workspace, respectively. Additionally, 50 robots have a maximum range of 8000 m, while the rest of 50 robots have a maximum range of 20000 m. The experimental results are presented in Fig. 5, where Fig. 5(a) represents the average computation time cost for solving task allocation, and Fig. 5(b) represents the average total travel distance required for robots to complete tasks. From Fig. 5(a), it is apparent that our proposed Range-TAP achieves the shortest average total distance compared to the other three methods in most cases, while its average computation time is close to the best-performing LSTA algorithm. Significantly, when the number of tasks exceeds 420, our method also demonstrates the shortest average computation time. Moreover, when the number of tasks is 200, our method saves several kilometers of total travel distance compared to the best-performing LRCA, which is significant for saving robots’ energy consumption. Overall, our method demonstrates superior performance in computation time and solution quality for task allocation in almost all cases. 

![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/400a8eaec8d8739a75f81460b4fd7ad8aa7ac02fc5e58cafec14341cf6de55bc.jpg)


![image](https://cdn-mineru.openxlab.org.cn/result/2026-05-27/972aaf57-2ca2-4cb8-bb17-b51993eabf9c/6be0c9c4fa43de517350c5d4a897060c3517ab493f381d32432d89815adc66f1.jpg)



Fig. 5. The evaluation results in the large-sized scenario: (a) The average computation time of task allocation for all robot. (b) The average total travel distance required for robots to complete all tasks.


# VI. CONCLUSION

In this letter, we propose a novel multi-robot task allocation and path planning pipeline considering the robots’ maximum range constraints. We first introduce a fast path planner to obtain the obstacle avoidance path length in the task assignment phase, in which the experiments show that the proposed path planner is an order of magnitude faster than the current advanced planner. Then, we integrate the proposed path planner into an auction-based task allocation method to overcome the coupling problem between task allocation and path planning. Moreover, we propose a novel lazy auction strategy that saves unnecessary repetitive calculations, accelerating the convergence of the task allocation algorithm without affecting the solution quality. Finally, extensive simulation and real-world experiments show the effectiveness and practicality of our proposed pipeline. In future work, we strive to overcome the dynamic collision problem among robots in dense, dynamic environments while improving the task allocation algorithm and providing theoretical guarantees. 

# REFERENCES



[1] Z. Chen, J. Alonso-Mora, X. Bai, D. D. Harabor, and P. J. Stuckey, “Integrated task assignment and path planning for capacitated multiagent pickup and delivery,” IEEE Robotics and Automation Letters, vol. 6, no. 3, pp. 5816–5823, Jul. 2021. 





[2] A. B. Alhassan, X. Zhang, H. Shen, and H. Xu, “Power transmission line inspection robots: A review, trends and challenges for future research,” International Journal of Electrical Power & Energy Systems, vol. 118, p. 105862, Jun. 2020. 





[3] B. Zhou, H. Xu, and S. Shen, “Racer: Rapid collaborative exploration with a decentralized multi-uav system,” IEEE Transactions on Robotics, vol. 39, no. 3, pp. 1816–1835, 2023. 





[4] Y. Du, “Multi-uav search and rescue with enhanced a ∗ algorithm path planning in 3d environment,” International Journal of Aerospace Engineering, vol. 2023, pp. 1–18, Feb. 2023. 





[5] Z. Liu, H. Wei, H. Wang, H. Li, and H. Wang, “Integrated task allocation and path coordination for large-scale robot networks with uncertainties,” IEEE Transactions on Automation Science and Engineering, vol. 19, no. 4, pp. 2750–2761, Oct. 2022. 





[6] A. Camisa, A. Testa, and G. Notarstefano, “Multi-robot pickup and delivery via distributed resource allocation,” IEEE Transactions on Robotics, vol. 39, no. 2, pp. 1106–1118, Apr. 2023. 





[7] G. Xu, X. Kang, H. Yang, Y. Wu, W. Liu, J. Cao, and Y. Liu, “Distributed multi-vehicle task assignment and motion planning in dense environments,” IEEE Transactions on Automation Science and Engineering, pp. 1–13, 2023. 





[8] P. E. Hart, N. J. Nilsson, and B. Raphael, “A formal basis for the heuristic determination of minimum cost paths,” IEEE Transactions on Systems Science and Cybernetics, vol. 4, no. 2, pp. 100–107, Jul. 1968. 





[9] D. Harabor and A. Grastien, “Online graph pruning for pathfinding on grid maps,” Proceedings of the AAAI Conference on Artificial Intelligence, vol. 25, no. 1, pp. 1114–1119, Aug. 2011. 





[10] S. Karaman and E. Frazzoli, “Sampling-based algorithms for optimal motion planning,” The international journal of robotics research, vol. 30, no. 7, pp. 846–894, 2011. 





[11] O. Salzman and D. Halperin, “Asymptotically near-optimal rrt for fast, high-quality motion planning,” IEEE Transactions on Robotics, vol. 32, no. 3, pp. 473–483, 2016. 





[12] J. Wang, W. Chi, C. Li, C. Wang, and M. Q.-H. Meng, “Neural rrt*: Learning-based optimal path planning,” IEEE Transactions on Automation Science and Engineering, vol. 17, no. 4, pp. 1748–1758, 2020. 





[13] R. Yonetani, T. Taniai, M. Barekatain, M. Nishimura, and A. Kanezaki, “Path planning using neural a* search,” in International conference on machine learning. PMLR, 2021, pp. 12 029–12 039. 





[14] H.-L. Choi, L. Brunet, and J. P. How, “Consensus-based decentralized auctions for robust task allocation,” IEEE Transactions on Robotics, vol. 25, no. 4, pp. 912–926, Aug. 2009. 





[15] H.-S. Shin, T. Li, H.-I. Lee, and A. Tsourdos, “Sample greedy based task allocation for multiple robot systems,” Swarm Intelligence, vol. 16, no. 3, pp. 233–260, Sep. 2022. 





[16] T. Li, H.-S. Shin, and A. Tsourdos, “Efficient decentralized task allocation for uav swarms in multi-target surveillance missions,” in 2019 International Conference on Unmanned Aircraft Systems (ICUAS), Jun. 2019, pp. 61–68. 





[17] C. Wei, Z. Ji, and B. Cai, “Particle swarm optimization for cooperative multi-robot task allocation: A multi-objective approach,” IEEE Robotics and Automation Letters, vol. 5, no. 2, pp. 2530–2537, Apr. 2020. 





[18] J. Schwarzrock, I. Zacarias, A. L. Bazzan, R. Q. De Araujo Fernandes, L. H. Moreira, and E. P. De Freitas, “Solving task allocation problem in multi unmanned aerial vehicles systems using swarm intelligence,” Engineering Applications of Artificial Intelligence, vol. 72, pp. 10–20, Jun. 2018. 





[19] R. Zlot and A. Stentz, “Market-based multirobot coordination for complex tasks,” The International Journal of Robotics Research, vol. 25, no. 1, pp. 73–101, Jan. 2006. 





[20] E. Nunes and M. Gini, “Multi-robot auctions for allocation of tasks with temporal constraints,” Proceedings of the AAAI Conference on Artificial Intelligence, vol. 29, no. 1, Feb. 2015. 





[21] O. Shorinwa, R. N. Haksar, P. Washington, and M. Schwager, “Distributed multirobot task assignment via consensus admm,” IEEE Transactions on Robotics, vol. 39, no. 3, pp. 1781–1800, Jun. 2023. 





[22] G. Mateos, J. A. Bazerque, and G. B. Giannakis, “Distributed sparse linear regression,” IEEE Transactions on Signal Processing, vol. 58, no. 10, pp. 5262–5276, 2010. 





[23] M. Turpin, N. Michael, and V. Kumar, “Capt: Concurrent assignment and planning of trajectories for multiple robots,” The International Journal of Robotics Research, vol. 33, no. 1, pp. 98–112, 2014. 





[24] F. Nawaz and M. Ornik, “Multiagent, multitarget path planning in markov decision processes,” IEEE Transactions on Automatic Control, vol. 68, no. 12, pp. 7560–7574, Dec. 2023. 





[25] V. Nguyen, P. Obermeier, T. Son, T. Schaub, and W. Yeoh, “Generalized target assignment and path finding using answer set programming,” Proceedings of the International Symposium on Combinatorial Search, vol. 10, no. 1, pp. 194–195, 2019. 





[26] A. Aryan, M. Modi, I. Saha, R. Majumdar, and S. Mohalik, “Optimal integrated task and path planning and its application to multi-robot pickup and delivery,” arXiv preprint arXiv:2403.01277, 2024. 





[27] L. De Moura and N. Bjørner, “Z3: An efficient smt solver,” in International conference on Tools and Algorithms for the Construction and Analysis of Systems. Springer, 2008, pp. 337–340. 





[28] H. Zhang, J. Chen, J. Li, B. Williams, and S. Koenig, “Multi-agent path finding for precedence-constrained goal sequences,” in International Joint Conference on Autonomous Agents and Multiagent Systems (AAMAS), 2022. 





[29] K. Okumura and X. Defago, “Solving simultaneous target assignment ´ and path planning efficiently with time-independent execution,” Artificial Intelligence, vol. 321, p. 103946, Aug. 2023. 





[30] J. Li, Y. Xiong, and J. She, “Uav path planning for target coverage task in dynamic environment,” IEEE Internet of Things Journal, vol. 10, no. 20, pp. 17 734–17 745, 2023. 





[31] H. Gao, X. Zhou, X. Xu, Y. Lan, and Y. Xiao, “Amarl: An attentionbased multiagent reinforcement learning approach to the min-max multiple traveling salesmen problem,” IEEE Transactions on Neural Networks and Learning Systems, 2023. 





[32] D. He, W. Xu, N. Chen, F. Kong, C. Yuan, and F. Zhang, “Point-lio: Robust high-bandwidth light detection and ranging inertial odometry,” Advanced Intelligent Systems, vol. 5, no. 7, p. 2200459, 2023. 

