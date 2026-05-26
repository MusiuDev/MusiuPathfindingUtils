using System.Collections.Generic;
using System.Linq;
using Pathfinding;
using UnityEngine;

public static class PathfindingExtensions
{
  public static List<Graph> SplitIntoConnectedComponents(this Graph graph, int minComponentSize = 0, bool refreshCache = false)
  {
    Dictionary<ushort, List<Edge>> adjacencyList = new();
    foreach (var edge in graph.EdgesCache)
    {
      if (!adjacencyList.ContainsKey(edge.posA.Id))
      {
        adjacencyList[edge.posA.Id] = new List<Edge>();
      }
      adjacencyList[edge.posA.Id].Add(edge);

      if (!adjacencyList.ContainsKey(edge.posB.Id))
      {
        adjacencyList[edge.posB.Id] = new List<Edge>();
      }
      adjacencyList[edge.posB.Id].Add(edge);
    }


    HashSet<ushort> visited = new HashSet<ushort>();
    List<List<Edge>> subgraphs = new List<List<Edge>>();

    foreach (var node in adjacencyList.Keys)
    {
      if (visited.Contains(node)) continue;

      List<Edge> subgraphEdges = new List<Edge>();
      Queue<ushort> queue = new Queue<ushort>();
      queue.Enqueue(node);
      visited.Add(node);

      while (queue.Count > 0)
      {
        ushort current = queue.Dequeue();
        foreach (var edge in adjacencyList[current])
        {
          if (subgraphEdges.Contains(edge))
          {
            continue;
          }
          subgraphEdges.Add(edge);

          ushort neighbor = edge.posA.Id == current ? edge.posB.Id : edge.posA.Id;
          if (!visited.Contains(neighbor))
          {
            visited.Add(neighbor);
            queue.Enqueue(neighbor);
          }
        }
      }
      subgraphs.Add(subgraphEdges);
    }

    subgraphs = subgraphs.OrderByDescending(sg => sg.Count).ToList();

    List<Graph> result = new List<Graph>();
    foreach (var subgraph in subgraphs)
    {
      if (subgraph.Count >= minComponentSize)
      {
        result.Add(new Graph(subgraph));
      }
    }

    return result;
  }

  public static void AddGraph(this Graph graph, Graph otherGraph, GraphRefreshMode refreshCache)
  {
    foreach (var edge in otherGraph.EdgesCache)
    {
      graph.AddEdge(edge, GraphRefreshMode.DontRefresh);
    }
    if (refreshCache == GraphRefreshMode.RefreshCache)
    {
      graph.RefreshCache();
    }
  }

  public static Graph MergeGraphs(List<Graph> graphs, GraphRefreshMode refreshCache)
  {
    Graph mergedGraph = new Graph();
    foreach (var graph in graphs)
    {
      mergedGraph.AddGraph(graph, GraphRefreshMode.DontRefresh);
    }
    if (refreshCache == GraphRefreshMode.RefreshCache)
    {
      mergedGraph.RefreshCache();
    }
    return mergedGraph;
  }

  public static Node GetNodeAtWorldPosition(this Graph graph, Vector2 worldPosition, byte maxDistance = 1)
  {
    NodePos nodePos = worldPosition.ToNodePos();
    Node node = graph.GetNode(nodePos);
    if (node.IsValid)
    {
      return node;
    }

    // If the exact node isn't found, get all nodes in an area around the target position and find the closest one
    List<Node> nearbyNodes = graph.GetNodesInArea(nodePos, maxDistance);
    if (nearbyNodes.Count == 0)
    {
      return Node.Invalid;
    }

    // Find the closest node among the nearby nodes to the target position
    Node closestNode = nearbyNodes[0];
    float closestDistanceSqr = closestNode.DistanceSquaredToWorldPosition(worldPosition);
    foreach (Node nearbyNode in nearbyNodes)
    {
      float distanceSqr = nearbyNode.DistanceSquaredToWorldPosition(worldPosition);
      if (distanceSqr < closestDistanceSqr)
      {
        closestNode = nearbyNode;
        closestDistanceSqr = distanceSqr;
      }
    }
    return closestNode;
  }


  private static List<Node> GetNodesInArea(this Graph graph, NodePos center, byte radius)
  {
    List<Node> nodesInArea = new List<Node>();
    int minX = Mathf.Max(0, center.x - radius);
    int maxX = Mathf.Min(byte.MaxValue, center.x + radius);
    int minY = Mathf.Max(0, center.y - radius);
    int maxY = Mathf.Min(byte.MaxValue, center.y + radius);

    for (int x = minX; x <= maxX; x++)
    {
      for (int y = minY; y <= maxY; y++)
      {
        NodePos nodePos = new NodePos((byte)x, (byte)y);
        Node node = graph.GetNode(nodePos);
        if (node.IsValid)
        {
          nodesInArea.Add(node);
        }
      }
    }
    return nodesInArea;
  }

  public static Vector2 ToVector2(this NodePos nodePos)
  {
    return new Vector2(nodePos.x, nodePos.y);
  }

  public static Vector3 ToVector3(this NodePos nodePos, float z = 0f)
  {
    return new Vector3(nodePos.x, nodePos.y, z);
  }

  public static NodePos ToNodePos(this Vector2 vector)
  {
    byte x = (byte)Mathf.RoundToInt(vector.x);
    byte y = (byte)Mathf.RoundToInt(vector.y);
    return new NodePos(x, y);
  }

  public static NodePos ToNodePos(this Vector3 vector)
  {
    byte x = (byte)Mathf.RoundToInt(vector.x);
    byte y = (byte)Mathf.RoundToInt(vector.y);
    return new NodePos(x, y);
  }

  private static float DistanceSquaredToWorldPosition(this Node node, Vector2 worldPosition)
  {
    Vector2 nodeWorldPos = node.position.ToVector2();
    return (nodeWorldPos - worldPosition).sqrMagnitude;
  }

  public static bool ContainsNode(this Graph graph, Node node)
  {
    return graph.GetNode(node.position).IsValid;
  }

  public static bool ContainsNode(this Graph graph, NodePos nodePos)
  {
    return graph.GetNode(nodePos).IsValid;
  }

  public static Rect GetBoundingBox(this Graph graph)
  {
    List<Node> nodes = graph.GetNodes();
    if (nodes.Count == 0)
    {
      return new Rect(0, 0, 0, 0);
    }

    float minX = nodes.Min(n => n.position.x);
    float maxX = nodes.Max(n => n.position.x);
    float minY = nodes.Min(n => n.position.y);
    float maxY = nodes.Max(n => n.position.y);

    return new Rect(minX, minY, maxX - minX, maxY - minY);
  }

  public static ProximityMap CombineShortestDistances(List<ProximityMap> distancesList, Graph subgraph = null)
  {
    Dictionary<ushort, float> combinedDistances = new Dictionary<ushort, float>();
    foreach (var map in distancesList)
    {
      foreach (var kvp in map)
      {
        if (subgraph != null && !subgraph.ContainsNode(new Node(new NodePos(kvp.Key))))
        {
          continue; // Skip nodes that aren't in the subgraph if a subgraph is provided
        }

        if (combinedDistances.ContainsKey(kvp.Key))
        {
          combinedDistances[kvp.Key] = Mathf.Min(combinedDistances[kvp.Key], kvp.Value);
        }
        else
        {
          combinedDistances[kvp.Key] = kvp.Value;
        }
      }
    }
    return new ProximityMap(combinedDistances);
  }

  public static ProximityMap IniniteProximityMap(Graph graph)
  {
    Dictionary<ushort, float> infiniteDistances = new Dictionary<ushort, float>();
    foreach (var node in graph.GetNodes())
    {
      infiniteDistances[node.Id] = float.PositiveInfinity;
    }
    return new ProximityMap(infiniteDistances);
  }

  public static void LimitToGraph(this ProximityMap proximityMap, Graph graph)
  {
    HashSet<ushort> validNodeIds = new HashSet<ushort>(graph.GetNodes().Select(n => n.Id));
    List<ushort> keysToRemove = new List<ushort>();
    foreach (var kvp in proximityMap)
    {
      if (!validNodeIds.Contains(kvp.Key))
      {
        keysToRemove.Add(kvp.Key);
      }
    }
    foreach (var key in keysToRemove)
    {
      proximityMap.Remove(key);
    }
  }

  public static NodePos ToNode(this ushort nodeId)
  {
    return NodePos.Decode(nodeId);
  }

  public static SimplePath GetOptimalRoute(this Graph graph, NodePos start, List<NodePos> targets, NodePos end)
  {
    if (targets.Count == 0)
    {
      return new SimplePath(new List<NodePos> { start, end }, AStar.FindPath(graph, start, end).TotalCost);
    }
    else if (targets.Count == 1)
    {
      List<NodePos> path = new List<NodePos> { start, targets[0], end };
      float cost = AStar.FindPath(graph, start, targets[0]).TotalCost + AStar.FindPath(graph, targets[0], end).TotalCost;
      return new SimplePath(path, cost);
    }

    List<NodePos> allPositions = new List<NodePos> { start };
    allPositions.AddRange(targets);
    allPositions.Add(end);
    int total = allPositions.Count;
    float[,] matrix = Dijkstra.DistanceMatrix(graph, allPositions);
    List<int> optimaIndices = TspSolver.GetOptimalRoute(matrix);
    List<NodePos> finalPath = optimaIndices.Select(index => allPositions[index]).ToList();
    float totalCost = 0f;
    for (int i = 0; i < finalPath.Count - 1; i++)
    {
      NodePair pair = new NodePair(finalPath[i], finalPath[i + 1]);
      totalCost += AStar.FindPath(graph, finalPath[i], finalPath[i + 1]).TotalCost;
    }
    return new SimplePath(finalPath, totalCost);
  }

  public static SimplePath GetOptimalRouteIntuitive(this Graph graph, NodePos start, List<NodePos> targets, NodePos end)
  {
    if (targets.Count == 0)
    {
      return new SimplePath(new List<NodePos> { start, end }, AStar.FindPath(graph, start, end).TotalCost);
    }
    else if (targets.Count == 1)
    {
      List<NodePos> path = new List<NodePos> { start, targets[0], end };
      float earlyCost = AStar.FindPath(graph, start, targets[0]).TotalCost + AStar.FindPath(graph, targets[0], end).TotalCost;
      return new SimplePath(path, earlyCost);
    }

    ProximityMap proximityMap = Dijkstra.GetProximityMapForNode(graph, start);
    NodePos closestTarget = NodePos.Invalid;
    if (targets.Count > 0)
    {
      closestTarget = targets.OrderBy(t => proximityMap[t.Id]).First();
    }

    if (targets.Count == 2)
    {
      NodePos farthestNode = targets.First(t => t != closestTarget);
      List<NodePos> path = new List<NodePos> { start, closestTarget, farthestNode, end };
      float earlyCost2 = 0;
      earlyCost2 += AStar.FindPath(graph, start, closestTarget).TotalCost;
      earlyCost2 += AStar.FindPath(graph, closestTarget, farthestNode).TotalCost;
      earlyCost2 += AStar.FindPath(graph, farthestNode, end).TotalCost;
      return new SimplePath(path, earlyCost2);
    }

    List<NodePos> remainingTargets = targets.Where(t => t != closestTarget).ToList();
    SimplePath subPath = GetOptimalRoute(graph, closestTarget, remainingTargets, end);
    List<NodePos> finalPath = new List<NodePos> { start };
    finalPath.AddRange(subPath.Nodes);
    float totalCost = AStar.FindPath(graph, start, closestTarget).TotalCost + subPath.TotalCost;
    return new SimplePath(finalPath, totalCost);
  }

}

