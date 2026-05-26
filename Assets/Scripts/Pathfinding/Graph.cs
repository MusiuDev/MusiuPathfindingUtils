using System;
using System.Collections.Generic;
using UnityEngine;

namespace Pathfinding
{
  [System.Serializable]
  public class Graph
  {
    public List<uint> edgeIds = new List<uint>();

    private List<Edge> m_edgesCache = new List<Edge>();
    public List<Edge> EdgesCache => m_edgesCache;

    private List<Node> m_nodeCache;
    public List<Node> GetNodes() => m_nodeCache;

    private Dictionary<ushort, Node> m_nodesLookup;
    public Dictionary<ushort, Node> GetNodesLookup() => m_nodesLookup;

    public Graph()
    {
      m_nodeCache = new List<Node>();
      m_nodesLookup = new Dictionary<ushort, Node>();
    }

    public Graph(List<Edge> edges)
    {
      this.edgeIds = GetEdgeIdsFromEdges(edges);
      RefreshCache();
    }

    private List<uint> GetEdgeIdsFromEdges(List<Edge> edges)
    {
      List<uint> edgeIds = new List<uint>(edges.Count);
      foreach (var edge in edges)
      {
        edgeIds.Add(edge.Id);
      }
      return edgeIds;
    }

    public Node GetNode(NodePos pos)
    {
      if (m_nodesLookup == null)
      {
        Debug.LogError("Node lookup dictionary is null. Make sure to call RefreshCache() after modifying edges.");
        return Node.Invalid;
      }
      if (m_nodesLookup.TryGetValue(pos.Id, out Node node))
      {
        return node;
      }
      else
      {
        return Node.Invalid;
      }
    }

    public void AddEdge(Edge edge, GraphRefreshMode refreshCache)
    {
      edgeIds.Add(edge.Id);
      if (refreshCache == GraphRefreshMode.RefreshCache)
      {
        RefreshCache();
      }
    }

    public void RefreshCache()
    {
      m_nodeCache = new List<Node>();
      m_edgesCache = new List<Edge>(edgeIds.Count);
      Dictionary<ushort, Node> nodeDict = new Dictionary<ushort, Node>();

      foreach (uint edgeId in edgeIds)
      {
        Edge edge = Edge.Decode(edgeId);
        m_edgesCache.Add(edge);

        if (!nodeDict.ContainsKey(edge.posA.Id))
        {
          nodeDict[edge.posA.Id] = new Node(edge.posA);
        }
        if (!nodeDict.ContainsKey(edge.posB.Id))
        {
          nodeDict[edge.posB.Id] = new Node(edge.posB);
        }

        nodeDict[edge.posA.Id].AddNeighbor(edge.posB, edge.Cost);
        nodeDict[edge.posB.Id].AddNeighbor(edge.posA, edge.Cost);
      }
      m_nodeCache.AddRange(nodeDict.Values);
      this.m_nodesLookup = nodeDict;
    }
  }

  #region Node POS and Node structs
  [System.Serializable]
  public struct NodePos : System.IEquatable<NodePos>, System.IComparable<NodePos>
  {
    public byte x;
    public byte y;
    private ushort? m_id;
    public ushort Id
    {
      get
      {
        if (!m_id.HasValue)
        {
          m_id = Encode(x, y);
        }
        return m_id.Value;
      }
    }

    public NodePos(byte x, byte y)
    {
      this.x = x;
      this.y = y;
      this.m_id = Encode(x, y);
    }


    /// <summary>
    /// Constructs a NodePos from a unique ushort ID using the inverse of Szudzik's function.
    /// </summary>
    /// <param name="id">The unique ushort ID representing the NodePos.</param>
    /// <returns>A NodePos corresponding to the given ID.</returns>
    /// <remarks>
    /// I don't like that this constructor has to create a temporary NodePos to call ToID, but it keeps the logic for converting to/from ID in one place.
    /// </remarks>
    public NodePos(ushort id)
    {
      NodePos pos = Decode(id);
      this.x = pos.x;
      this.y = pos.y;
      this.m_id = id;
    }

    public bool IsValid => Id != ushort.MaxValue;

    public override string ToString()
    {
      return $"({x}, {y})";
    }

    public bool Equals(NodePos other)
    {
      return this.Id == other.Id;
    }

    public override bool Equals(object obj)
    {
      if (obj is NodePos other)
      {
        return Equals(other);
      }
      return false;
    }

    //implicit conversion to ushort for convenience
    public static implicit operator ushort(NodePos pos)
    {
      return pos.Id;
    }

    public override int GetHashCode()
    {
      const int p1 = 73856093;
      const int p2 = 83492791;
      return (x * p1) ^ (y * p2);
    }

    public int CompareTo(NodePos other)
    {
      return this.Id.CompareTo(other.Id);
    }

    public static float Distance(NodePos a, NodePos b)
    {
      float num = a.x - b.x;
      float num2 = a.y - b.y;
      return (float)Mathf.Sqrt(num * num + num2 * num2);
    }

    public static ushort Encode(byte x, byte y)
    {
      return Szudzik.Encode(x, y);
    }

    //Inverse of Szudzik's function to get back the original integers from the unique integer
    public static NodePos Decode(ushort z)
    {
      var (x, y) = Szudzik.Decode(z);
      return new NodePos(x, y);
    }

    public static NodePos Invalid => new NodePos(byte.MaxValue, byte.MaxValue);
  }

  [System.Serializable]
  public struct Node
  {
    private readonly ushort m_id;
    public readonly ushort Id => m_id;
    public NodePos position;
    private List<NodePos> m_neighbors;
    public IReadOnlyList<NodePos> Neighbors => m_neighbors;
    private List<float> m_costs;
    public IReadOnlyList<float> Costs => m_costs;
    public Dictionary<ushort, float> costsMap;

    public Node(byte x, byte y)
    {
      this.position = new NodePos(x, y);
      this.m_id = NodePos.Encode(x, y);
      this.m_neighbors = new List<NodePos>();
      this.m_costs = new List<float>();
      this.costsMap = new Dictionary<ushort, float>();
    }

    public Node(NodePos position)
    {
      this.m_id = NodePos.Encode(position.x, position.y);
      this.position = position;
      this.m_neighbors = new List<NodePos>();
      this.m_costs = new List<float>();
      this.costsMap = new Dictionary<ushort, float>();
    }

    public void AddNeighbor(NodePos neighborPos, float cost)
    {
      m_neighbors.Add(neighborPos);
      m_costs.Add(cost);
      costsMap[neighborPos.Id] = cost;
    }

    public bool GetCostToNeighbor(NodePos neighborPos, out float resultCost)
    {
      if (costsMap.TryGetValue(neighborPos.Id, out float cost))
      {
        resultCost = cost;
        return true;
      }

      resultCost = float.PositiveInfinity;
      return false;
    }

    public readonly bool IsValid => Id != ushort.MaxValue;

    public static Node Invalid => new Node(NodePos.Invalid);
  }
  #endregion

  #region Edge struct

  [System.Serializable]
  public struct Edge : System.IEquatable<Edge>
  {
    public NodePos posA;
    public NodePos posB;
    private float m_cost;
    public float Cost => m_cost;

    private uint? m_id;
    public uint Id
    {
      get
      {
        if (!m_id.HasValue)
        {
          m_id = Encode(this);
        }
        return m_id.Value;
      }
    }

    public Edge(NodePos nodeA, NodePos nodeB)
    {
      if (nodeA.CompareTo(nodeB) < 0)
      {
        this.posA = nodeA;
        this.posB = nodeB;
      }
      else
      {
        this.posA = nodeB;
        this.posB = nodeA;
      }
      this.m_cost = NodePos.Distance(nodeA, nodeB);
      this.m_id = Encode(posA.Id, posB.Id);
    }

    public bool Equals(Edge other)
    {
      return this.Id == other.Id;
    }

    public override bool Equals(object obj)
    {
      if (obj is Edge other)
      {
        return Equals(other);
      }
      return false;
    }

    public override int GetHashCode()
    {
      return Id.GetHashCode();
    }

    //Szudzik's function for pairing two integers into one unique integer
    public static uint Encode(Edge edge)
    {
      return Encode(edge.posA.Id, edge.posB.Id);
    }

    public static uint Encode(ushort x, ushort y)
    {
      return Szudzik.EncodeOrdered(x, y);
    }


    //Inverse of Szudzik's function to get back the original integers from the unique integer
    public static Edge Decode(uint z)
    {
      var (idA, idB) = Szudzik.DecodeOrdered(z);
      return new Edge(NodePos.Decode(idA), NodePos.Decode(idB));
    }
  }
  #endregion

  public enum GraphRefreshMode
  {
    DontRefresh,
    RefreshCache,
  }

  public struct NodePair : IEquatable<NodePair>
  {
    public NodePos from;
    public NodePos to;
    private uint? m_id;
    public uint Id
    {
      get
      {
        if (!m_id.HasValue)
        {
          m_id = Encode(this);
        }
        return m_id.Value;
      }
    }

    public NodePair(NodePos posA, NodePos posB)
    {
      this.from = posA;
      this.to = posB;
      this.m_id = Encode(posA, posB);
    }

    public bool Equals(NodePair other)
    {
      return this.Id == other.Id;
    }

    public override bool Equals(object obj)
    {
      if (obj is NodePair other)
      {
        return Equals(other);
      }
      return false;
    }

    public override int GetHashCode()
    {
      return Id.GetHashCode();
    }

    public static uint Encode(NodePair pair)
    {
      return Encode(pair.from, pair.to);
    }

    public static uint Encode(NodePos from, NodePos to)
    {
      return Szudzik.EncodeOrdered(from.Id, to.Id);
    }

    public static NodePair Decode(uint z)
    {
      var (idFrom, idTo) = Szudzik.DecodeOrdered(z);
      return new NodePair(NodePos.Decode(idFrom), NodePos.Decode(idTo));
    }
  }
}

