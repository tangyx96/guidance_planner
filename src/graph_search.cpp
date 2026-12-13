#include "guidance_planner/graph_search.h"

#include <guidance_planner/graph.h>
#include <guidance_planner/types/paths.h>

using namespace GuidancePlanner;

/// 初始化无状态的 DFS 搜索器。每个搜索请求的递归栈和结果容器均由调用方提供。
GraphSearch::GraphSearch() {}

/// 从 L 的末节点深度优先枚举到指定 goal 的路径，将命中路径追加到该目标独立的 T。
/// 每层优先收录可直连的目标，随后展开剩余邻接项，只接受时间不倒退且 ID 未出现在本分支的节点。
/// 入口检查 max_paths，递归消费与恢复 L 的末项，T 保留发现顺序供后续排序和拓扑筛选。
void GraphSearch::Search(const Graph &graph, unsigned int max_paths, std::vector<Node *> &L, std::vector<GeometricPath> &T, const Node *goal)
{
  // L 是当前递归分支，T 是本次指定目标的结果。每层先检查能否直接到目标再向其他邻居深入，
  // 因而限额保留的是按邻接顺序发现的前几条路径。成本排序和拓扑比较留给 GlobalGuidance。
  // Stop if the maximum number of paths was reached
  if (T.size() >= max_paths)
    return;

  // Get the last visited node
  Node *l = L.back();

  // Check for the goal
  for (auto &neighbour : l->neighbours_)
  {
    // 只排除时间更早的邻居，时间相等的节点仍由本分支的访问记录阻止重复进入。
    if (neighbour->point_.Time() < l->point_.Time())
      continue;

    if (HasBeenVisited(L, neighbour))
      continue;

    // If we have reached the goal
    if (goal->id_ == neighbour->id_)
    {
      // Add this last node to the path
      L.push_back(neighbour);

      // Add this path to the list
      T.emplace_back(L); // Create a new path object
      L.pop_back();
      break;
    }
  }

  // Add nodes to L and recursive calls
  for (auto &neighbour : l->neighbours_)
  {
    if (neighbour->point_.Time() < l->point_.Time()) // 和上面的目标扫描一样，只排除时间更早的邻居。
      continue;

    if (HasBeenVisited(L, neighbour) || goal->id_ == neighbour->id_)
      continue;

    L.push_back(neighbour);
    Search(graph, max_paths, L, T, goal); // Recursive search
    L.pop_back();
  }
}

/// 线性扫描当前分支上的节点 ID，命中相同 ID 就返回 true。
/// 回溯移出节点后其他分支仍可经过它，这个判断作用域限于当前 L。
bool GraphSearch::HasBeenVisited(const std::vector<Node *> &L, const Node *node)
{
  // 只在当前分支按节点 ID 查重。回溯后的另一条分支仍可经过同一个节点。
  for (auto &node_in_L : L)
  {
    if (node_in_L->id_ == node->id_)
      return true;
  }

  return false;
}