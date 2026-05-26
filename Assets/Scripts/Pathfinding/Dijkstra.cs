using System.Collections.Generic;
using UnityEngine;
namespace Pathfinding
{
    public static class Dijkstra
    {
        public static ProximityMap GetProximityMapForNode(Graph graph, NodePos source)
        {
            Dictionary<ushort, Node> nodesLookup = graph.GetNodesLookup();

            Dictionary<ushort, float> distances = new Dictionary<ushort, float>();
            List<Node> nodes = graph.GetNodes();
            foreach (var nodeId in nodesLookup.Keys)
            {
                distances[nodeId] = float.PositiveInfinity;
            }
            distances[source.Id] = 0f;

            SortedSet<ushort> unvisitedNodes = new SortedSet<ushort>(new ByDistanceComparer(distances));
            foreach (ushort nodeId in distances.Keys)
            {
                unvisitedNodes.Add(nodeId);
            }

            ushort current = source.Id;

            int safetyLoopEnder = 0;

            do
            {
                safetyLoopEnder++;
                Node currentNode = nodesLookup[current];
                float currentCost = distances[current];
                for (int i = 0; i < currentNode.Neighbors.Count; i++)
                {
                    NodePos neighbor = currentNode.Neighbors[i];
                    if (!unvisitedNodes.Contains(neighbor.Id))
                    {
                        continue;
                    }

                    float costToNeighbor = currentNode.Costs[i];
                    float newCost = currentCost + costToNeighbor;
                    if (newCost < distances[neighbor.Id])
                    {
                        unvisitedNodes.Remove(neighbor.Id); // Remove and re-add to update its position in the sorted set
                        distances[neighbor.Id] = newCost;
                        unvisitedNodes.Add(neighbor.Id);
                    }
                }
                unvisitedNodes.Remove(current);
                current = unvisitedNodes.Min;
            }
            while (safetyLoopEnder < ushort.MaxValue && current <= ushort.MaxValue && unvisitedNodes.Count > 0 && distances[current] < float.PositiveInfinity);

            return new ProximityMap(distances);
        }

        public static float[,] DistanceMatrix(Graph graph, List<NodePos> targets)
        {
            float[,] distanceMatrix = new float[targets.Count, targets.Count];
            for (int i = 0; i < targets.Count; i++)
            {
                ProximityMap proximityMap = GetProximityMapForNode(graph, targets[i]);
                for (int j = 0; j < targets.Count; j++)
                {
                    distanceMatrix[i, j] = proximityMap.Getdistance(targets[j].Id);
                }
            }
            return distanceMatrix;
        }
    }
}



