using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace Pathfinding
{
  public static class AStar
  {
    private const float TurnPenaltyFactor = 0.1f;
    private const float GoalHeadingPenaltyFactor = 0.05f;

    private static float Heuristic(NodePos a, NodePos b)
    {
      return NodePos.Distance(a, b);
    }

    private static float GetTurnPenalty(Node previousNode, Node currentNode, NodePos nextNodePos, float edgeCost)
    {
      Vector2 prevDir = (currentNode.position.ToVector2() - previousNode.position.ToVector2()).normalized;
      Vector2 nextDir = (nextNodePos.ToVector2() - currentNode.position.ToVector2()).normalized;
      float dot = Mathf.Clamp(Vector2.Dot(prevDir, nextDir), -1f, 1f);
      float turnAmount = 1f - dot;
      return edgeCost * TurnPenaltyFactor * turnAmount;
    }

    private static float GetGoalHeadingPenalty(Node currentNode, NodePos nextNodePos, Node goalNode, float edgeCost)
    {
      Vector2 toGoal = goalNode.position.ToVector2() - currentNode.position.ToVector2();
      if (toGoal.sqrMagnitude <= Mathf.Epsilon)
      {
        return 0f;
      }

      Vector2 goalDir = toGoal.normalized;
      Vector2 nextDir = (nextNodePos.ToVector2() - currentNode.position.ToVector2()).normalized;
      float dot = Mathf.Clamp(Vector2.Dot(nextDir, goalDir), -1f, 1f);
      float headingMismatch = 1f - dot;
      return edgeCost * GoalHeadingPenaltyFactor * headingMismatch;
    }

    public static Path FindPath(Graph graph, NodePos startPos, NodePos goalPos, bool preferStraightPaths = true)
    {
      var nodesLookup = graph.GetNodesLookup();
      if (!nodesLookup.ContainsKey(startPos.Id) || !nodesLookup.ContainsKey(goalPos.Id))
      {
        Debug.LogError("Start or goal node not found in graph.");
        return null;
      }

      Node startNode = nodesLookup[startPos.Id];
      Node goalNode = nodesLookup[goalPos.Id];

      return FindPath(graph, startNode, goalNode, preferStraightPaths);
    }

    public static Path FindPath(Graph graph, Node start, Node goal, bool preferStraightPaths = true)
    {
      var openList = new List<ushort> { start.Id };
      var closedList = new HashSet<ushort>();

      // Dictionaries to hold g(n), h(n), and parent pointers
      var gScore = new Dictionary<ushort, float> { [start.Id] = 0 };
      var hScore = new Dictionary<ushort, float> { [start.Id] = Heuristic(start.position, goal.position) };
      var parentMap = new Dictionary<ushort, Node>();

      while (openList.Count > 0)
      {
        // Find node in open list with the lowest F score
        ushort currentId = openList.OrderBy(node => gScore[node] + hScore[node]).First();
        Node currentNode = graph.GetNodesLookup()[currentId];

        if (currentNode.Id == goal.Id)
        {
          return ReconstructPath(parentMap, currentNode);
        }

        openList.Remove(currentId);
        closedList.Add(currentId);

        var currentNeighbors = currentNode.Neighbors;
        var currentNeighborCosts = currentNode.Costs;

        for (int i = 0; i < currentNeighbors.Count; i++)
        {
          NodePos neighbor = currentNeighbors[i];
          float costToNeighbor = currentNeighborCosts[i];
          if (closedList.Contains(neighbor.Id)) continue;


          if (preferStraightPaths)
          {
            float turnPenalty = 0f;
            if (parentMap.TryGetValue(currentId, out Node previousNode))
            {
              turnPenalty = GetTurnPenalty(previousNode, currentNode, neighbor, costToNeighbor);
            }

            float goalHeadingPenalty = GetGoalHeadingPenalty(currentNode, neighbor, goal, costToNeighbor);
            costToNeighbor += turnPenalty + goalHeadingPenalty;
          }

          // Tentative gScore (current gScore + distance to neighbor)
          float tentativeGScore = gScore[currentId] + costToNeighbor;

          if (!gScore.ContainsKey(neighbor.Id) || tentativeGScore < gScore[neighbor.Id])
          {
            // Update gScore and hScore
            gScore[neighbor.Id] = tentativeGScore;
            hScore[neighbor.Id] = Heuristic(neighbor, goal.position);

            // Set the current node as the parent of the neighbor
            parentMap[neighbor.Id] = currentNode;

            if (!openList.Contains(neighbor.Id))
            {
              openList.Add(neighbor.Id);
            }
          }
        }
      }

      return null; // No path found
    }

    private static Path ReconstructPath(Dictionary<ushort, Node> parentMap, Node current)
    {
      var path = new List<Node> { current };

      while (parentMap.ContainsKey(current.Id))
      {
        current = parentMap[current.Id];
        path.Add(current);
      }

      path.Reverse();
      return new Path(path);
    }

  }
}


