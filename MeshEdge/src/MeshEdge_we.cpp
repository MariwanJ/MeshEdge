// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_we.h"
#include <algorithm>
#include <climits>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

 // ============================================================================
 // Local helpers (e3d_vec / e3d_mat / MeshEdge_vertex / MeshEdge_face / digraph)
 // ============================================================================

glm::vec3 vec_cross(const glm::vec3& a, const glm::vec3& b) {
    return glm::cross(a, b);
}

glm::vec3 vec_norm(const glm::vec3& a) {
    const float length = glm::length(a);
    return length == 0.0f ? glm::vec3(0.0f) : a / length;
}

// e3d_vec:normal/3
glm::vec3 vec_normal(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
    return vec_norm(vec_cross(b - a, c - b));
}

glm::vec3 vec_average(const std::vector<glm::vec3>& Ns) {
    if (Ns.empty()) throw std::invalid_argument("cannot average an empty vector list");
    glm::vec3 sum(0.0f);
    for (const glm::vec3& normal : Ns) sum += normal;
    return sum / static_cast<float>(Ns.size());
}

// e3d_mat:mul_point/2
glm::vec3 mul_point(const mat_t& M, const glm::vec3& p) {
    const glm::vec4 transformed = M.m * glm::vec4(p, 1.0f);
    return glm::vec3(transformed);
}

template <class M>
std::vector<int> keys_of(const M& Tab) {
    std::vector<int> Keys;
    for (typename M::const_iterator it = Tab.begin(); it != Tab.end(); ++it) Keys.push_back(it->first);
    return Keys;
}

// MeshEdge_vertex:fold/4 -- F(Edge, Face, const edge_t&) for each edge around V
template <class F>
void vertex_fold(F f, int V, const we_t& We) {
    int Start = We.vs.at(V).edge, Edge = Start;
    do {
        const edge_t& Rec = We.es.at(Edge);
        int Next, Face;
        if (Rec.vs == V) { Next = Rec.ltsu; Face = Rec.lf; }
        else if (Rec.ve == V) { Next = Rec.rtsu; Face = Rec.rf; }
        else throw std::logic_error("vertex_fold: broken winged-edge structure");
        f(Edge, Face, Rec);
        Edge = Next;
    } while (Edge != Start);
}

// MeshEdge_face:fold/4 -- F(V, Edge, const edge_t&) for each edge around Face
template <class F>
void face_fold(F f, int Face, const we_t& We) {
    int Start = We.fs.at(Face).edge, Edge = Start;
    do {
        const edge_t& Rec = We.es.at(Edge);
        int V, Next;
        if (Rec.lf == Face) { V = Rec.vs; Next = Rec.ltpr; }
        else if (Rec.rf == Face) { V = Rec.ve; Next = Rec.rtpr; }
        else throw std::logic_error("face_fold: broken winged-edge structure");
        f(V, Edge, Rec);
        Edge = Next;
    } while (Edge != Start);
}

// ---- digraph -----------------------------------------------------------------
struct digraph_t {
    std::vector<int> order;
    std::map<int, std::vector<int> > out;
    void add_vertex(int v) { if (!out.count(v)) { out[v]; order.push_back(v); } }
    void add_edge(int a, int b) { add_vertex(a); add_vertex(b); out[a].push_back(b); }
};

struct scc_state_t {
    const digraph_t& G;
    std::map<int, int> index, low;
    std::set<int> onstack;
    std::vector<int> stack;
    std::vector<std::vector<int> > result;
    int counter;
    explicit scc_state_t(const digraph_t& g) : G(g), counter(0) {}
};

void scc_visit(scc_state_t& S, int V) {
    S.index[V] = S.low[V] = S.counter++;
    S.stack.push_back(V);
    S.onstack.insert(V);
    const std::vector<int>& Ws = S.G.out.at(V);
    for (size_t i = 0; i < Ws.size(); ++i) {
        int W = Ws[i];
        if (!S.index.count(W)) { scc_visit(S, W); S.low[V] = std::min(S.low[V], S.low[W]); }
        else if (S.onstack.count(W)) S.low[V] = std::min(S.low[V], S.index[W]);
    }
    if (S.low[V] == S.index[V]) {
        std::vector<int> Comp; int W;
        do { W = S.stack.back(); S.stack.pop_back(); S.onstack.erase(W); Comp.push_back(W); } while (W != V);
        bool Cyclic = Comp.size() > 1;
        if (!Cyclic) Cyclic = std::find(Ws.begin(), Ws.end(), V) != Ws.end();
        if (Cyclic) { std::reverse(Comp.begin(), Comp.end()); S.result.push_back(Comp); }
    }
}

// digraph_utils:cyclic_strong_components/1
std::vector<std::vector<int> > cyclic_strong_components(const digraph_t& G) {
    scc_state_t S(G);
    for (size_t i = 0; i < G.order.size(); ++i)
        if (!S.index.count(G.order[i])) scc_visit(S, G.order[i]);
    return S.result;
}

// digraph:get_cycle/2 (DFS), Path = [V,c1,...,ck,V]
bool get_cycle_dfs(const digraph_t& G, int V, int Cur, std::vector<int>& Path, std::set<int>& Seen) {
    const std::vector<int>& Ns = G.out.at(Cur);
    for (size_t i = 0; i < Ns.size(); ++i) {
        int C = Ns[i];
        if (C == V) {
            if (Path.size() >= 2) { Path.push_back(V); return true; }
            continue;
        }
        if (Seen.count(C)) continue;
        Seen.insert(C); Path.push_back(C);
        if (get_cycle_dfs(G, V, C, Path, Seen)) return true;
        Path.pop_back(); Seen.erase(C);
    }
    return false;
}

typedef std::map<edge_name_t, std::set<std::pair<int, half_edge_t> > > half_tab_t;

void build_face_edges(std::vector<std::pair<int, int> >& Es, int Face, half_tab_t& Acc) {
    for (size_t i = 0; i + 2 < Es.size(); ++i) {
        std::pair<int, int>& Pred = Es[i];
        std::pair<int, int>& E0 = Es[i + 1];
        std::pair<int, int>& Succ = Es[i + 2];
        half_edge_t Rec;
        Rec.face = Face;
        Rec.pred = MeshEdge_we::edge_name(Pred);
        Rec.succ = MeshEdge_we::edge_name(Succ);
        if (E0.first < E0.second)
            Acc[E0].insert(std::make_pair((int)SIDE_RIGHT, Rec));
        else if (E0.second < E0.first)
            Acc[edge_name_t(E0.second, E0.first)].insert(std::make_pair((int)SIDE_LEFT, Rec));
        else
            Acc[E0].insert(std::make_pair((int)SIDE_SAME, Rec));
    }
}

bool half_edge_t::operator<(const half_edge_t& o) const {
    return std::tie(face, pred, succ) < std::tie(o.face, o.pred, o.succ);
}

// ============================================================================
// build - Build winged-edge structures from faces and vertices
// ============================================================================

we_t MeshEdge_we::build(faces_t& Faces, std::vector<glm::vec3>& Vs) {
    std::vector<edge_name_t> HardEdges;
    return MeshEdge_we::build(Faces, Vs, HardEdges);
}

we_t MeshEdge_we::build(const faces_t& Faces, const std::vector<glm::vec3>& Vs) {
    faces_t MutableFaces = Faces;
    std::vector<glm::vec3> MutableVertices = Vs;
    std::vector<edge_name_t> HardEdges;
    return MeshEdge_we::build(MutableFaces, MutableVertices, HardEdges);
}

we_t MeshEdge_we::build(const faces_t& Faces, const std::vector<glm::vec3>& Vs,
                     const std::vector<edge_name_t>& HardEdges) {
    faces_t MutableFaces = Faces;
    std::vector<glm::vec3> MutableVertices = Vs;
    std::vector<edge_name_t> MutableHardEdges = HardEdges;
    return MeshEdge_we::build(MutableFaces, MutableVertices, MutableHardEdges);
}

we_t MeshEdge_we::build(mat_t* Matrix, faces_t& Faces,
                     std::vector<glm::vec3>& Vs0, std::vector<edge_name_t>& HardEdges) {
    if (Matrix == nullptr) return MeshEdge_we::build(Faces, Vs0, HardEdges);      // identity
    std::vector<glm::vec3> Vs;
    for (size_t i = 0; i < Vs0.size(); ++i) Vs.push_back(mul_point(*Matrix, Vs0[i]));
    return MeshEdge_we::build(Faces, Vs, HardEdges);
}

we_t MeshEdge_we::build(faces_t& Faces, std::vector<glm::vec3>& Vs, std::vector<edge_name_t>& HardEdges) {
    // Build edges from faces
    std::pair<std::vector<raw_edge_t>, std::vector<bad_edge_t> > R = MeshEdge_we::build_edges(Faces);

    // Fill holes if needed
    std::vector<raw_edge_t> Es0;
    faces_t Fs;
    if (R.second.empty()) {
        Es0 = R.first;
        Fs = Faces;
    }
    else {
        Fs = MeshEdge_we::fill_holes(R.second, Faces);
        std::pair<std::vector<raw_edge_t>, std::vector<bad_edge_t> > R2 = MeshEdge_we::build_edges(Fs);
        if (!R2.second.empty()) throw std::invalid_argument("build: could not fill holes");
        Es0 = R2.first;
    }
    std::vector<numbered_edge_t> Es = MeshEdge_we::number_edges(Es0);

    // Build tables and return result
    return MeshEdge_we::build_rest(Es, Fs, Vs, HardEdges);
}

std::vector<numbered_edge_t> MeshEdge_we::build_edges_only(faces_t& Faces) {
    std::pair<std::vector<raw_edge_t>, std::vector<bad_edge_t> > R = MeshEdge_we::build_edges(Faces);
    if (!R.second.empty()) throw std::invalid_argument("build_edges_only: open or non-manifold mesh");
    return number_edges(R.first);
}

we_t MeshEdge_we::build_rest(std::vector<numbered_edge_t>& Es, faces_t& Fs,
                          std::vector<glm::vec3>& Vs, std::vector<edge_name_t>& HardEdges) {
    we_t We;
    We.he = vpairs_to_edges(HardEdges, Es);

    std::tuple<std::map<int, int>, std::map<int, edge_t>, std::map<int, int> > T = build_tables(Es);
    const std::map<int, int>& Vtab0 = std::get<0>(T);
    const std::map<int, int>& Ftab0 = std::get<2>(T);
    We.es = std::get<1>(T);

    // fill_in_vertices: i:th used vertex <-> i:th position
    if (Vtab0.size() != Vs.size()) throw std::invalid_argument("vertex count mismatch");
    size_t i = 0;
    for (std::map<int, int>::const_iterator it = Vtab0.begin(); it != Vtab0.end(); ++it, ++i) {
        vtx_t Vtx; Vtx.edge = it->second; Vtx.pos = Vs[i];
        We.vs[it->first] = Vtx;
    }
    // build_faces: i:th used face <-> i:th input face
    if (Ftab0.size() != Fs.size()) throw std::invalid_argument("face count mismatch");
    i = 0;
    for (std::map<int, int>::const_iterator it = Ftab0.begin(); it != Ftab0.end(); ++it, ++i) {
        face_t F; F.edge = it->second; F.mat = Fs[i].first;
        We.fs[it->first] = F;
    }

    size_t Max = std::max(We.es.size(), std::max(We.fs.size(), We.vs.size()));
    We.first_id = 0;
    We.next_id = static_cast<int>(Max) + 2;
    return We;
}

// ============================================================================
// build_edges - Build edges from faces
//   Returns {Good,Bad}: edges with matching left/right half-edges, and the rest.
// ============================================================================

std::pair<std::vector<raw_edge_t>, std::vector<bad_edge_t> > MeshEdge_we::build_edges(faces_t& Faces) {
    half_tab_t Tab;
    for (size_t Face = 0; Face < Faces.size(); ++Face) {
        // Build edges for this face
        std::vector<std::pair<int, int> > Pairs = MeshEdge_we::pairs(Faces[Face].second);
        build_face_edges(Pairs, static_cast<int>(Face), Tab);
    }

    std::vector<raw_edge_t> Good;
    std::vector<bad_edge_t> Bad;
    for (half_tab_t::const_iterator it = Tab.begin(); it != Tab.end(); ++it) {
        const std::set<std::pair<int, half_edge_t> >& Hs = it->second;
        std::vector<half_edge_t> Left, Right;
        for (std::set<std::pair<int, half_edge_t> >::const_iterator h = Hs.begin(); h != Hs.end(); ++h) {
            if (h->first == SIDE_LEFT) Left.push_back(h->second);
            else if (h->first == SIDE_RIGHT) Right.push_back(h->second);
        }
        if (Left.size() == Right.size()) {
            for (size_t i = 0; i < Left.size(); ++i) {
                raw_edge_t E; E.name = it->first; E.l = Left[i]; E.r = Right[i];
                Good.push_back(E);
            }
        }
        else {
            bad_edge_t B; B.name = it->first; B.halves = Hs;
            Bad.push_back(B);
        }
    }
    return std::make_pair(Good, Bad);
}

// ============================================================================
// edge_name / number_edges / vpairs_to_edges
// ============================================================================

edge_name_t MeshEdge_we::edge_name(edge_name_t& E) {
    return E.first < E.second ? E : edge_name_t(E.second, E.first);
}

std::vector<numbered_edge_t> MeshEdge_we::number_edges(std::vector<raw_edge_t>& Es) {
    std::vector<numbered_edge_t> Tab;
    int Edge = 1;
    for (size_t i = 0; i < Es.size(); ++i) {
        numbered_edge_t N; N.name = Es[i].name; N.edge = Edge++; N.l = Es[i].l; N.r = Es[i].r;
        Tab.push_back(N);
    }
    return Tab;
}

std::set<int> MeshEdge_we::vpairs_to_edges(std::vector<edge_name_t>& HardEdges,
                                        std::vector<numbered_edge_t>& Es) {
    std::set<int> Htab;
    if (HardEdges.empty()) return Htab;
    std::set<edge_name_t> HardNames;
    for (size_t i = 0; i < HardEdges.size(); ++i) HardNames.insert(edge_name(HardEdges[i]));
    for (size_t i = 0; i < Es.size(); ++i)
        if (HardNames.count(Es[i].name)) Htab.insert(Es[i].edge);
    return Htab;
}

// ============================================================================
// pairs - Generate vertex pairs from a face's vertices
//   (directed, in the same order as the Erlang version)
// ============================================================================

std::vector<std::pair<int, int> > MeshEdge_we::pairs(std::vector<int>& Vs) {
    if (Vs.size() == 3) {
        int a = Vs[0], b = Vs[1], c = Vs[2];
        std::vector<int> Two;
        if (a == b) { Two.push_back(a); Two.push_back(c); return pairs(Two); }
        if (a == c) { Two.push_back(a); Two.push_back(b); return pairs(Two); }
        if (b == c) { Two.push_back(b); Two.push_back(a); return pairs(Two); }
    }
    std::vector<std::pair<int, int> > result;
    if (Vs.size() == 2) {
        result.push_back({ Vs[1], Vs[0] }); result.push_back({ Vs[0], Vs[1] });
        result.push_back({ Vs[1], Vs[0] }); result.push_back({ Vs[0], Vs[1] });
        return result;
    }
    if (Vs.size() < 3) throw std::invalid_argument("face with fewer than 2 vertices");

    result.push_back({ Vs[2], Vs[1] });
    result.push_back({ Vs[1], Vs[0] });
    result.push_back({ Vs[0], Vs.back() });
    for (size_t i = Vs.size() - 1; i-- > 0; )          // newest-first, like Erlang's accumulator
        result.push_back({ Vs[i + 1], Vs[i] });
    return result;
}

// ============================================================================
// fill_holes - Add hole faces for open boundary loops
// ============================================================================

faces_t MeshEdge_we::fill_holes(std::vector<bad_edge_t>& Es, faces_t& Acc) {
    digraph_t G;
    for (size_t i = 0; i < Es.size(); ++i) {
        if (Es[i].halves.size() != 1) continue;
        int Side = Es[i].halves.begin()->first;
        if (Side == SIDE_RIGHT)     G.add_edge(Es[i].name.first, Es[i].name.second);
        else if (Side == SIDE_LEFT) G.add_edge(Es[i].name.second, Es[i].name.first);
    }
    faces_t Holes;
    std::vector<std::vector<int> > C = cyclic_strong_components(G);
    for (size_t i = 0; i < C.size(); ++i) {
        int V = C[i].front();
        std::vector<int> Path(1, V);
        std::set<int> Seen; Seen.insert(V);
        if (get_cycle_dfs(G, V, V, Path, Seen)) {
            std::vector<int> Vs(Path.begin() + 1, Path.end());
            if (Vs.size() >= 3) Holes.push_back(std::make_pair((int)MAT_HOLE, Vs));
        }
    }
    faces_t Out(Holes.rbegin(), Holes.rend());          // each hole is prepended
    Out.insert(Out.end(), Acc.begin(), Acc.end());
    return Out;
}

// ============================================================================
// build_tables - Build vertex, edge, and face tables
//   Vtab: vertex -> first edge,  Etab: edge -> edge_t,  Ftab: face -> first edge
// ============================================================================

std::tuple<std::map<int, int>, std::map<int, edge_t>, std::map<int, int> >
MeshEdge_we::build_tables(std::vector<numbered_edge_t>& Es) {
    // Build edge map for face/vertex lookups
    std::map<std::pair<int, edge_name_t>, int> Emap;
    for (size_t i = 0; i < Es.size(); ++i) {
        Emap[std::make_pair(Es[i].l.face, Es[i].name)] = Es[i].edge;
        Emap[std::make_pair(Es[i].r.face, Es[i].name)] = Es[i].edge;
    }

    std::map<int, int> Vtab, Ftab;
    std::map<int, edge_t> Etab;
    for (size_t i = 0; i < Es.size(); ++i) {
        const numbered_edge_t& N = Es[i];
        edge_t E;
        E.vs = N.name.first;  E.ve = N.name.second;
        E.lf = N.l.face;      E.rf = N.r.face;
        E.ltpr = Emap.at(std::make_pair(N.l.face, N.l.pred));
        E.ltsu = Emap.at(std::make_pair(N.l.face, N.l.succ));
        E.rtpr = Emap.at(std::make_pair(N.r.face, N.r.pred));
        E.rtsu = Emap.at(std::make_pair(N.r.face, N.r.succ));
        Etab[N.edge] = E;

        int Keys_f[2] = { E.lf, E.rf };
        int Keys_v[2] = { E.vs, E.ve };
        for (int k = 0; k < 2; ++k) {
            std::map<int, int>::iterator f = Ftab.find(Keys_f[k]);
            if (f == Ftab.end() || N.edge < f->second) Ftab[Keys_f[k]] = N.edge;
            std::map<int, int>::iterator v = Vtab.find(Keys_v[k]);
            if (v == Vtab.end() || N.edge < v->second) Vtab[Keys_v[k]] = N.edge;
        }
    }
    return std::make_tuple(Vtab, Etab, Ftab);
}

// ============================================================================
// new_wrap_range - Allocate a range of IDs
//   Returns the range tuple {Current,BaseId,Inc,NumIds} used by id/2 and bump_id/1.
// ============================================================================

std::pair<std::vector<int>, we_t> MeshEdge_we::new_wrap_range(int Items, int Inc, we_t& We) {
    int NumIds = Items * Inc;
    std::vector<int> Range = { 0, We.next_id, Inc, NumIds };

    we_t new_we = We;
    new_we.next_id += NumIds;
    return std::make_pair(Range, new_we);
}

// ============================================================================
// id - Calculate ID based on position in range
// ============================================================================

int MeshEdge_we::id(int N, std::vector<int>& Ids) {
    int Current = Ids[0];
    int BaseId = Ids[1];
    int NumIds = Ids[3];

    return BaseId + ((Current + N) % NumIds);
}

// ============================================================================
// bump_id - Increment ID counter
// ============================================================================

std::vector<int> MeshEdge_we::bump_id(std::vector<int>& Ids) {
    if (Ids.size() < 4) return {};

    int NewId = Ids[0] + Ids[2];
    return { NewId, Ids[1], Ids[2], Ids[3] };
}

// ============================================================================
// new_id - Allocate a single ID
// ============================================================================

std::pair<int, we_t> MeshEdge_we::new_id(we_t& We) {
    int NewId = We.next_id;
    we_t new_we = We;
    new_we.next_id++;
    return std::make_pair(NewId, new_we);
}

// ============================================================================
// new_ids - Allocate multiple IDs at once (returns Id, Id+1, ... Id+N-1)
// ============================================================================

std::pair<std::vector<int>, we_t> MeshEdge_we::new_ids(int N, const we_t& We) {
    std::vector<int> ids(N);

    for (int i = 0; i < N; ++i) {
        ids[i] = We.next_id + i;
    }

    we_t new_we = We;
    new_we.next_id += N;
    return std::make_pair(ids, new_we);
}

// ============================================================================
// invert_normals - Invert face normals
// ============================================================================

we_t MeshEdge_we::invert_normals(we_t& We) {
    we_t new_we = We;

    for (std::map<int, edge_t>::iterator it = new_we.es.begin(); it != new_we.es.end(); ++it) {
        edge_t& e = it->second;
        // Swap vertex order to invert normal direction
        std::swap(e.vs, e.ve);
        // Swap predecessor/successor on both sides
        std::swap(e.ltpr, e.ltsu);
        std::swap(e.rtpr, e.rtsu);
    }

    return new_we;
}

// ============================================================================
// merge - Merge two winged-edge structures
// ============================================================================

we_t MeshEdge_we::merge(we_t& We0, we_t& We1) {
    std::vector<we_t> Wes = { We0, We1 };
    return merge(Wes);
}

// ============================================================================
// merge - Merge multiple winged-edge structures
// ============================================================================

we_t MeshEdge_we::merge(std::vector<we_t>& Wes) {
    if (Wes.empty()) return we_t();
    if (Wes.size() == 1) return Wes[0];

    // Renumber overlapping structures so that all ids are disjoint
    std::tuple<std::vector<we_t>, int, int> R = merge_renumber(Wes);
    const std::vector<we_t>& merged = std::get<0>(R);

    we_t We;       // ids are disjoint now, so merging the tables is a plain union
    for (size_t i = 0; i < merged.size(); ++i) {
        We.vs.insert(merged[i].vs.begin(), merged[i].vs.end());
        We.es.insert(merged[i].es.begin(), merged[i].es.end());
        We.fs.insert(merged[i].fs.begin(), merged[i].fs.end());
        We.he.insert(merged[i].he.begin(), merged[i].he.end());
    }
    We.first_id = std::get<1>(R);
    We.next_id = std::get<2>(R);
    return We;
}

// ============================================================================
// merge_renumber - Sort by first_id, renumber structures with overlapping ids
//   Returns {Wes, FirstId, NextId}
// ============================================================================

std::tuple<std::vector<we_t>, int, int> MeshEdge_we::merge_renumber(std::vector<we_t>& Wes0) {
    // Sort by first_id to ensure proper ordering
    std::vector<we_t> sorted = Wes0;
    std::stable_sort(sorted.begin(), sorted.end(), [](const we_t& a, const we_t& b) {
        return a.first_id < b.first_id;
                     });

    std::vector<we_t> Done(1, sorted[0]), NotDone;
    for (size_t i = 1; i < sorted.size(); ++i) {
        if (sorted[i].first_id >= Done.back().next_id) Done.push_back(sorted[i]);
        else NotDone.push_back(sorted[i]);
    }
    int Next = Done.back().next_id;
    for (size_t i = NotDone.size(); i-- > 0; ) {
        we_t We = renumber(NotDone[i], Next);
        Next = We.next_id;
        Done.push_back(We);
    }
    return std::make_tuple(Done, sorted[0].first_id, Next);
}

// ============================================================================
// renumber - Renumber IDs in a winged-edge structure
// ============================================================================

we_t MeshEdge_we::renumber(we_t& We) {
    return renumber(We, We.next_id);
}

we_t MeshEdge_we::renumber(we_t& We, int Id) {
    rootset_t RootSet;
    return MeshEdge_we::renumber(We, Id, RootSet).first;
}

std::pair<we_t, rootset_t> MeshEdge_we::renumber(we_t& We, int Id, rootset_t& RootSet0) {
    std::pair<std::map<int, int>, int> E = make_map(keys_of(We.es), Id);
    std::pair<std::map<int, int>, int> V = make_map(keys_of(We.vs), Id);
    std::pair<std::map<int, int>, int> F = make_map(keys_of(We.fs), Id);
    std::map<int, int>& Emap = E.first;
    std::map<int, int>& Vmap = V.first;
    std::map<int, int>& Fmap = F.first;

    we_t new_we;

    // Renumber vertices
    for (std::map<int, vtx_t>::const_iterator p = We.vs.begin(); p != We.vs.end(); ++p) {
        const auto mapped = renum_vertex(p->first, p->second, Emap, Vmap);
        new_we.vs.emplace(mapped.first, mapped.second);
    }

    // Renumber edges
    for (std::map<int, edge_t>::const_iterator p = We.es.begin(); p != We.es.end(); ++p) {
        const auto mapped = renum_edge(p->first, p->second, Emap, Vmap, Fmap);
        new_we.es.emplace(mapped.first, mapped.second);
    }

    // Renumber faces
    for (std::map<int, face_t>::const_iterator p = We.fs.begin(); p != We.fs.end(); ++p) {
        const auto mapped = renum_face(p->first, p->second, Emap, Fmap);
        new_we.fs.emplace(mapped.first, mapped.second);
    }

    // Renumber hard edges
    for (std::set<int>::const_iterator p = We.he.begin(); p != We.he.end(); ++p)
        new_we.he.insert(renum_hard_edge(*p, Emap));

    // Map the rootset
    rootset_t RootSet = RootSet0;
    for (size_t i = 0; i < RootSet.size(); ++i) {
        const std::map<int, int>* M = nullptr;
        switch (RootSet[i].kind) {
        case ROOT_VERTEX: M = &Vmap; break;
        case ROOT_EDGE:   M = &Emap; break;
        case ROOT_FACE:   M = &Fmap; break;
        case ROOT_BODY:   break;
        }
        if (M) for (size_t j = 0; j < RootSet[i].ids.size(); ++j) RootSet[i].ids[j] = M->at(RootSet[i].ids[j]);
    }

    new_we.first_id = Id;
    new_we.next_id = std::max(V.second, std::max(E.second, F.second));
    return std::make_pair(new_we, RootSet);
}

// ============================================================================
// make_map - Create mapping from old to new IDs
// ============================================================================

std::pair<std::map<int, int>, int> MeshEdge_we::make_map(const std::vector<int>& Keys, int Id0) {
    std::map<int, int> Map;

    for (size_t i = 0; i < Keys.size(); ++i) {
        Map.insert(std::make_pair(Keys[i], Id0++));
    }

    return std::make_pair(Map, Id0);
}

// ============================================================================
// renum_vertex - Renumber a vertex and its edge reference
// ============================================================================

std::pair<int, vtx_t> MeshEdge_we::renum_vertex(int V0, const vtx_t& Rec0,
                                             const std::map<int, int>& Emap,
                                             const std::map<int, int>& Vmap) {
    int V = Vmap.at(V0);
    vtx_t Rec = Rec0;
    Rec.edge = Emap.at(Rec0.edge);
    return std::make_pair(V, Rec);
}

// ============================================================================
// renum_edge - Renumber an edge's references
// ============================================================================

std::pair<int, edge_t> MeshEdge_we::renum_edge(int Edge0, const edge_t& Rec0,
                                            const std::map<int, int>& Emap,
                                            const std::map<int, int>& Vmap,
                                            const std::map<int, int>& Fmap) {
    int Edge = Emap.at(Edge0);
    edge_t Rec;
    Rec.vs = Vmap.at(Rec0.vs);
    Rec.ve = Vmap.at(Rec0.ve);
    Rec.lf = Fmap.at(Rec0.lf);
    Rec.rf = Fmap.at(Rec0.rf);
    Rec.ltpr = Emap.at(Rec0.ltpr);
    Rec.ltsu = Emap.at(Rec0.ltsu);
    Rec.rtpr = Emap.at(Rec0.rtpr);
    Rec.rtsu = Emap.at(Rec0.rtsu);
    return std::make_pair(Edge, Rec);
}

// ============================================================================
// renum_face - Renumber a face and its edge reference
// ============================================================================

std::pair<int, face_t> MeshEdge_we::renum_face(int Face0, const face_t& Rec0,
                                            const std::map<int, int>& Emap,
                                            const std::map<int, int>& Fmap) {
    int Face = Fmap.at(Face0);
    face_t Rec = Rec0;
    Rec.edge = Emap.at(Rec0.edge);
    return std::make_pair(Face, Rec);
}

int MeshEdge_we::renum_hard_edge(int Edge0, const std::map<int, int>& Emap) {
    return Emap.at(Edge0);
}

// ============================================================================
// separate - Split a combined winged-edge structure into connected parts
//   (the last part found comes first, as in the Erlang version)
// ============================================================================

std::vector<we_t> MeshEdge_we::separate(const we_t& We0) {
    we_t We = We0;
    std::vector<we_t> Acc;

    while (!We.es.empty()) {
        std::map<int, edge_t> NewEtab;
        std::set<int> Ws;
        Ws.insert(We.es.begin()->first);
        while (!Ws.empty()) {
            int Edge = *Ws.begin();
            Ws.erase(Ws.begin());
            if (NewEtab.count(Edge)) continue;
            edge_t Rec = We.es.at(Edge);
            We.es.erase(Edge);
            NewEtab[Edge] = Rec;
            Ws.insert(Rec.ltpr); Ws.insert(Rec.ltsu); Ws.insert(Rec.rtpr); Ws.insert(Rec.rtsu);
        }

        // copy_dependents
        we_t NewWe;
        NewWe.es = NewEtab;
        int Min = INT_MAX, Max = -1;
        for (std::map<int, edge_t>::const_iterator p = NewEtab.begin(); p != NewEtab.end(); ++p) {
            const edge_t& Rec = p->second;
            NewWe.vs[Rec.vs] = We0.vs.at(Rec.vs);
            NewWe.vs[Rec.ve] = We0.vs.at(Rec.ve);
            NewWe.fs[Rec.lf] = We0.fs.at(Rec.lf);
            NewWe.fs[Rec.rf] = We0.fs.at(Rec.rf);
            if (We0.he.count(p->first)) NewWe.he.insert(p->first);
            int Ids[5] = { Rec.vs, Rec.ve, Rec.lf, Rec.rf, p->first };
            for (int k = 0; k < 5; ++k) { Min = std::min(Min, Ids[k]); Max = std::max(Max, Ids[k]); }
        }
        NewWe.first_id = Min;
        NewWe.next_id = Max + 1;
        Acc.push_back(NewWe);
    }
    std::reverse(Acc.begin(), Acc.end());
    return Acc;
}

// ============================================================================
// transform_vs - Transform all vertices according to the matrix
// ============================================================================

we_t MeshEdge_we::transform_vs(mat_t& Matrix, we_t& We) {
    we_t new_we = We;
    for (std::map<int, vtx_t>::iterator p = new_we.vs.begin(); p != new_we.vs.end(); ++p)
        p->second.pos = mul_point(Matrix, p->second.pos);
    return new_we;
}

// ============================================================================
// normals - Calculate normals (one entry per face, in descending face order)
// ============================================================================

std::vector<face_normals_t> MeshEdge_we::normals(we_t& We) {
    // Face normals (extra fast version: first corner of the face only)
    std::map<int, glm::vec3> FaceNormals;
    for (std::map<int, face_t>::const_iterator p = We.fs.begin(); p != We.fs.end(); ++p) {
        const edge_t& E = We.es.at(p->second.edge);
        int A, B, Next;
        if (E.lf == p->first) { A = E.vs; B = E.ve; Next = E.ltpr; }
        else { A = E.ve; B = E.vs; Next = E.rtpr; }
        const edge_t& N = We.es.at(Next);
        int C = (N.vs == B) ? N.ve : N.vs;
        FaceNormals[p->first] = vec_normal(We.vs.at(A).pos, We.vs.at(B).pos, We.vs.at(C).pos);
    }

    // vertex_normals: vertices touching a hard edge are "hard", the rest "soft"
    std::set<int> HardVs;
    for (std::set<int>::const_iterator h = We.he.begin(); h != We.he.end(); ++h) {
        const edge_t& E = We.es.at(*h);
        HardVs.insert(E.vs); HardVs.insert(E.ve);
    }

    // Graph of {V,Face} nodes connected across non-hard edges
    std::map<std::pair<int, int>, std::vector<std::pair<int, int> > > G;
    for (std::set<int>::const_iterator v = HardVs.begin(); v != HardVs.end(); ++v) {
        int V = *v;
        vertex_fold([&](int Edge, int, const edge_t& Rec) {
            if (We.he.count(Edge)) return;
            std::pair<int, int> Lf(V, Rec.lf), Rf(V, Rec.rf);
            G[Lf].push_back(Rf); G[Rf].push_back(Lf);
                    }, V, We);
    }

    std::map<int, pos_normal_t> VtxNormals;      // soft vertices only
    for (std::map<int, vtx_t>::const_iterator p = We.vs.begin(); p != We.vs.end(); ++p) {
        if (HardVs.count(p->first)) continue;
        std::vector<glm::vec3> Ns;
        vertex_fold([&](int, int Face, const edge_t&) { Ns.push_back(FaceNormals.at(Face)); },
                    p->first, We);
        pos_normal_t PN; PN.pos = p->second.pos; PN.normal = vec_average(Ns);
        VtxNormals[p->first] = PN;
    }

    // n_face
    std::vector<face_normals_t> Ns;
    for (std::map<int, face_t>::const_iterator p = We.fs.begin(); p != We.fs.end(); ++p) {
        int Face = p->first;
        face_normals_t R; R.mat = p->second.mat;
        face_fold([&](int V, int, const edge_t&) {
            std::map<int, pos_normal_t>::const_iterator it = VtxNormals.find(V);
            if (it != VtxNormals.end()) { R.vs.push_back(it->second); return; }
            // hard_vtx_normal: average of the faces reachable from {V,Face}
            std::set<std::pair<int, int> > Seen;
            std::vector<std::pair<int, int> > Stack(1, std::make_pair(V, Face));
            Seen.insert(Stack.back());
            while (!Stack.empty()) {
                std::pair<int, int> Cur = Stack.back(); Stack.pop_back();
                std::map<std::pair<int, int>, std::vector<std::pair<int, int> > >::const_iterator g = G.find(Cur);
                if (g == G.end()) continue;
                for (size_t k = 0; k < g->second.size(); ++k)
                    if (Seen.insert(g->second[k]).second) Stack.push_back(g->second[k]);
            }
            std::vector<glm::vec3> Fns;
            for (std::set<std::pair<int, int> >::const_iterator s = Seen.begin(); s != Seen.end(); ++s)
                Fns.push_back(FaceNormals.at(s->second));
            pos_normal_t PN; PN.pos = We.vs.at(V).pos; PN.normal = vec_average(Fns);
            R.vs.push_back(PN);
                  }, Face, We);
        std::reverse(R.vs.begin(), R.vs.end());       // Erlang accumulates by prepending
        Ns.push_back(R);
    }
    std::reverse(Ns.begin(), Ns.end());
    return Ns;
}

// ============================================================================
// new_items - Return all items in NewWe that are not in OldWe
// ============================================================================

template <class Tab>
std::set<int> new_items_1(const Tab& T, int Wid, int NewWid) {
    std::set<int> Items;
    if (NewWid - Wid < 32) {
        for (int i = Wid; i < NewWid; ++i) if (T.count(i)) Items.insert(i);
    }
    else {
        for (typename Tab::const_iterator it = T.begin(); it != T.end(); ++it)
            if (it->first >= Wid) Items.insert(it->first);
    }
    return Items;
}

std::set<int> MeshEdge_we::new_items(item_kind_t Kind, we_t& OldWe, we_t& NewWe) {
    switch (Kind) {
    case ITEM_VERTEX: return new_items_1(NewWe.vs, OldWe.next_id, NewWe.next_id);
    case ITEM_EDGE:   return new_items_1(NewWe.es, OldWe.next_id, NewWe.next_id);
    default:          return new_items_1(NewWe.fs, OldWe.next_id, NewWe.next_id);
    }
}