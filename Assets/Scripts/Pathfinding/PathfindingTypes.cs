using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace Pathfinding
{
    public class ByDistanceComparer : IComparer<ushort>
    {
        private Dictionary<ushort, float> distances;

        public ByDistanceComparer(Dictionary<ushort, float> distances)
        {
            this.distances = distances;
        }

        public int Compare(ushort x, ushort y)
        {
            float distX = distances.ContainsKey(x) ? distances[x] : float.PositiveInfinity;
            float distY = distances.ContainsKey(y) ? distances[y] : float.PositiveInfinity;

            int comparison = distX.CompareTo(distY);
            if (comparison == 0)
            {
                return x.CompareTo(y); // Tie-breaker based on node ID
            }
            return comparison;
        }
    }

    public class ProximityMap : Dictionary<ushort, float>
    {
        public ProximityMap() : base() { }

        public ProximityMap(Dictionary<ushort, float> distances) : base(distances) { }

        public float Getdistance(ushort nodeId)
        {
            return this.ContainsKey(nodeId) ? this[nodeId] : float.PositiveInfinity;
        }

        public void FilterWhere(System.Func<ushort, float, bool> predicate)
        {
            var keysToRemove = this.Where(kvp => !predicate(kvp.Key, kvp.Value)).Select(kvp => kvp.Key).ToList();
            foreach (var key in keysToRemove)
            {
                this.Remove(key);
            }
        }
    }


    public class Path
    {
        private List<Node> nodes;
        public float TotalCost { get; private set; }
        public List<float> totalCosts { get; private set; }
        public int Count => nodes.Count;

        public Path(List<Node> nodes)
        {
            this.nodes = nodes;
            totalCosts = new List<float>();
            totalCosts.Add(0f); // Cost of the starting node is 0

            for (int i = 0; i < nodes.Count - 1; i++)
            {
                Node currentNode = nodes[i];
                Node nextNode = nodes[i + 1];
                if (currentNode.GetCostToNeighbor(nextNode.position, out float cost))
                {
                    float cumulativeCost = totalCosts.Last() + cost;
                    totalCosts.Add(cumulativeCost);
                }
                else
                {
                    Debug.LogError($"No cost found from node {currentNode} to neighbor {nextNode}");
                    throw new System.Exception($"Invalid path: Found a disconnection between node {currentNode} and {nextNode}");
                }
            }

            TotalCost = totalCosts.Last();
        }

        public Node this[int index] => nodes[index];

        public List<Node> ToList()
        {
            return new List<Node>(nodes);
        }

        public bool GetLerpedPosition(float normalizedDistance, out Vector2 resultPos)
        {
            if (nodes.Count == 0)
            {
                resultPos = Vector2.zero;
                return false;
            }

            if (normalizedDistance <= 0f)
            {
                resultPos = nodes[0].position.ToVector2();
                return true;
            }

            if (normalizedDistance >= 1f)
            {
                resultPos = nodes.Last().position.ToVector2();
                return true;
            }

            float targetDistance = normalizedDistance * TotalCost;
            int segmentIndex = FindSegmentIndex(targetDistance);
            Node segmentStartNode = nodes[segmentIndex];
            Node segmentEndNode = nodes[segmentIndex + 1];

            float segmentStartDistance = totalCosts[segmentIndex];
            float segmentEndDistance = totalCosts[segmentIndex + 1];
            float segmentLength = segmentEndDistance - segmentStartDistance;
            if (segmentLength <= 0f)
            {
                resultPos = segmentEndNode.position.ToVector2();
                return true;
            }

            float t = (targetDistance - segmentStartDistance) / segmentLength;
            Vector2 startPos = segmentStartNode.position.ToVector2();
            Vector2 endPos = segmentEndNode.position.ToVector2();
            resultPos = Vector2.Lerp(startPos, endPos, t);
            return true;
        }

        private int FindSegmentIndex(float targetDistance)
        {
            for (int i = 1; i < totalCosts.Count; i++)
            {
                if (totalCosts[i] >= targetDistance)
                {
                    return i - 1;
                }
            }
            return totalCosts.Count - 2; // Return the last segment if targetDistance exceeds total cost
        }
    }


    public class SimplePath
    {
        public List<NodePos> Nodes { get; private set; }
        public float TotalCost { get; private set; }

        public SimplePath()
        {
            this.Nodes = new List<NodePos>();
            this.TotalCost = 0f;
        }

        public SimplePath(List<NodePos> nodes, float totalCost)
        {
            this.Nodes = nodes;
            this.TotalCost = totalCost;
        }
    }
}
