#ifndef RULING_LINES
#define RULING_LINES

#include <box3.h>
#include <cross_field.h>

double Sign(
        const Eigen::Vector2d& p1,
        const Eigen::Vector2d& p2,
        const Eigen::Vector2d& p3
        ) {
    return (p1(0) - p3(0)) * (p2(1) - p3(1)) - (p2(0) - p3(0)) * (p1(1) - p3(1));
}

bool PointInTriangle(
        const Eigen::Vector2d& pt,
        const Eigen::Vector2d& v1,
        const Eigen::Vector2d& v2,
        const Eigen::Vector2d& v3
        ) {
    double d1, d2, d3;
    bool has_neg, has_pos;

    d1 = Sign(pt, v1, v2);
    d2 = Sign(pt, v2, v3);
    d3 = Sign(pt, v3, v1);

    has_neg = (d1 < 0) || (d2 < 0) || (d3 < 0);
    has_pos = (d1 > 0) || (d2 > 0) || (d3 > 0);

    return !(has_neg && has_pos);
}

class Accelerator {
    double r2 = 1.0;
    double x = 0.0;
    double y = 0.0;
    int face_idx = -1;

    std::vector<Accelerator> children;

public:

    Accelerator(
            const Eigen::MatrixXd& V, // vertices
            const Eigen::MatrixXi& F, // faces
            std::vector<int>& face_ids // face ids to process
            ) {
        // check if we are leaf node
        if (face_ids.size() == 1) {
            face_idx = face_ids[0];
            return;
        }
        // if we are not leaf record the bounding sphere
        double min_x = 1e6, min_y = 1e6, max_x = -1e6, max_y = -1e6;
        double verts = 0;
        for (int i = 0; i < face_ids.size(); i++) {
            int idx = face_ids[i];
            for (int j = 0; j < 3; j++) {
                x += V(F(idx,j), 0);
                y += V(F(idx,j), 1);
                verts += 1.0;
                if (min_x > V(F(idx, j), 0)) {
                    min_x = V(F(idx, j), 0);
                }
                if (min_y > V(F(idx, j), 1)) {
                    min_y = V(F(idx, j), 1);
                }
                if (max_x < V(F(idx, j), 0)) {
                    max_x = V(F(idx, j), 0);
                }
                if (max_y < V(F(idx, j), 1)) {
                    max_y = V(F(idx, j), 1);
                }
            }
        }
        x /= verts;
        y /= verts;
        double delta = max_x - min_x > max_y - min_y ? max_x - min_x : max_y - min_y;
        r2 = delta * delta * 0.75;
        // split space in 4 and keep constructing
        std::vector<int> ul;
        std::vector<int> ur;
        std::vector<int> bl;
        std::vector<int> br;
        for (int i = 0; i < face_ids.size(); i++) {
            int idx = face_ids[i];
            Eigen::Vector2d C = (V.row(F(idx, 0)) + V.row(F(idx, 1)) + V.row(F(idx, 2))) / 3.0;
            if (C(0) <= x && C(1) >= y) {
                ul.push_back(idx);
                continue;
            }
            if (C(0) >= x && C(1) >= y) {
                ur.push_back(idx);
                continue;
            }
            if (C(0) <= x && C(1) <= y) {
                bl.push_back(idx);
                continue;
            }
            if (C(0) >= x && C(1) <= y) {
                br.push_back(idx);
                continue;
            }
            br.push_back(idx);
            std::cout << "THE ONE THAT GOT AWAY ERROR\n";
        }
        if (ul.size() > 0) {
            children.push_back(Accelerator(V, F, ul));
        }
        if (ur.size() > 0) {
            children.push_back(Accelerator(V, F, ur));
        }
        if (bl.size() > 0) {
            children.push_back(Accelerator(V, F, bl));
        }
        if (br.size() > 0) {
            children.push_back(Accelerator(V, F, br));
        }
    }

    int Intersect(
            const Eigen::Vector2d& P,
            const Eigen::MatrixXd& V,
            const Eigen::MatrixXi& F,
            bool draw = false
            ) {
        // check if leaf node and intersect triangle
        if (children.size() == 0) {
            if (PointInTriangle(P, V.row(F(face_idx, 0)), V.row(F(face_idx, 1)), V.row(F(face_idx, 2)))) {
                return face_idx;
            }
            return -1;
        }
        // if not leaf check if point within bounding circle
        if (pow(P(0) - x, 2) + pow(P(1) - y, 2) > r2) {
            return -1;
        }
        // otherwise check all children
        for (int i = 0; i < children.size(); i++) {
            int intersect_id = children[i].Intersect(P, V, F, draw);
            if (intersect_id >= 0) {
                return intersect_id;
            }
        }
        return -1;
    }
};

struct Line {
public:
    Eigen::Vector2d C;
    Eigen::Vector2d d;
    std::vector<Eigen::Vector2d> ps;
    double score;
    int oid = -1;

    Line(Eigen::Vector2d& C, Eigen::Vector2d& d, double score = 0.0) : C(C), d(d), score(score) { };

    bool operator<(const Line& rhs) const {
        return score < rhs.score;
    }
    bool operator>(const Line& rhs) const {
        return score > rhs.score;
    }
};

std::pair<double, double> ComputeLineScore(
        const Eigen::MatrixXd& V, // vertices
        const Eigen::MatrixXi& F, // faces
        const Eigen::MatrixXd& field, // per face vector field direction of maximal curvature
        Line& line,
        Accelerator& A,
        double s
        ) {
    Eigen::Vector2d P(line.C(0), line.C(1));
    double step_size = 5e-2;
    double score = 0.0;
    double counter = 0.0;

    int iters = 0;
    while (true) {
        // move by direction
        P += (step_size * s) * line.d;
        iters++;
        counter += 1.0;
        // find location in mesh
        int idx = A.Intersect(P, V, F);
        // if outside of patch we stop
        if (idx < 0) {
            line.ps.push_back(P);
            break;
        }
        // get the vector field
        Eigen::Vector2d local_d = field.row(idx).normalized();
        // TODO compute goodness of match for now lets use dot product
        score += abs(local_d(0) * line.d(0) + local_d(1) * line.d(1));
    }

    return std::make_pair(score, counter);
}

double ComputeLineScore(
        const Eigen::MatrixXd& V, // vertices
        const Eigen::MatrixXi& F, // faces
        const Eigen::MatrixXd& field, // per face vector field direction of maximal curvature
        Line &line,
        Accelerator& A
        ) {
    double score = 0.0;
    double normalizer = 0.0;
    
    std::pair<double, double> t1 = ComputeLineScore(V, F, field, line, A, 1.0);
    std::pair<double, double> t2 = ComputeLineScore(V, F, field, line, A, -1.0);

    score = (t1.first + t2.first) / (t1.second + t2.second);

    return score;
}

void IntegrateLines(
        const Eigen::MatrixXd& V, // vertices
        const Eigen::MatrixXi& F, // faces
        const Eigen::MatrixXd& field, // per face vector field direction of maximal curvature
        std::vector<Line>& lines, // integrate lines
        Accelerator& A
        ) {
    // search for lines
    // TODO maybe we want fancier sampling
    for (int i = 0; i < F.rows(); i++) {
        // get line starting point
        Eigen::Vector2d C = (V.row(F(i, 0)) + V.row(F(i, 1)) + V.row(F(i, 2))) / 3.0;
        // get line direction from field
        Eigen::Vector2d d = field.row(i).normalized();
        // calculate line score
        Line line(C, d, 0.0);
        double score = ComputeLineScore(V, F, field, line, A);
        line.oid = i;
        // store the line
        lines.push_back(line);
    }
}

void AABBLine(
        const Eigen::Vector2d& C,
        const Eigen::Vector2d& d,
        const Eigen::Vector4d& AABB,
        Eigen::Vector4d& X
        ) {
    // good enough for vizualization and faster
    X(0) = C(0) - 5.0 * d(0);
    X(1) = C(1) - 5.0 * d(1);
    X(2) = C(0) + 5.0 * d(0);
    X(3) = C(1) + 5.0 * d(1);
}

enum Intersection {
    none,
    parallel,
    point
};

Intersection IntersectLines(
        Line& L1,
        Line& L2,
        Eigen::Vector2d& X
        ) {
    double x1 = L1.C(0);
    double y1 = L1.C(1);

    double x2 = L1.C(0) + L1.d(0);
    double y2 = L1.C(1) + L1.d(1);

    double x3 = L2.C(0);
    double y3 = L2.C(1);

    double x4 = L2.C(0) + L2.d(0);
    double y4 = L2.C(1) + L2.d(1);

    double denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);

    // treat parallel lines
    if (abs(denominator) < 1e-4) {
        if (abs(x1 - x3) <= 1e-3)
            return Intersection::parallel;

        return Intersection::none;
    }

    double x = (x1 * y2 - y1 * x2) * (x3 - x4) - (x1 - x2) * (x3 * y4 - y3 * x4);
    x /= denominator;
    double y = (x1 * y2 - y1 * x2) * (y3 - y4) - (y1 - y2) * (x3 * y4 - y3 * x4);
    y /= denominator;

    X(0) = x;
    X(1) = y;

    return Intersection::point;
}

bool IntersectLinesInMesh(
        Line& L1,
        Line& L2,
        const Eigen::MatrixXd& V, // vertices
        const Eigen::MatrixXi& F, // faces
        Accelerator &A
        ) {
    Eigen::Vector2d P;
    switch (IntersectLines(L1, L2, P)) {
    case Intersection::parallel:
        return true;
    case Intersection::point:
        return A.Intersect(P, V, F) >= 0;
    default:
        return false;
    }
}

void FilterLines(
        const Eigen::MatrixXd& V, // vertices
        const Eigen::MatrixXi& F, // faces
        std::vector<Line> lines,
        std::vector<Line>& filtered,
        Accelerator& A
        ) {
    // for each line collect all intersecting lines and push line in queue
    std::vector<std::set<int>> intersections(lines.size());
    for (int i = 0; i < lines.size(); i++) {
        lines[i].oid = i;
        for (int j = 0; j < lines.size(); j++) {
            if (i == j) continue;

            if (IntersectLinesInMesh(lines[i], lines[j], V, F, A)) {
                intersections[i].insert(j);
            }
        }
    }
    // sort lines
    std::sort(lines.begin(), lines.end());
    // while heap not empty
    int iter = 0;
    while (lines.size()>0) {
        // pick a line and add it to output
        filtered.push_back(lines.back());
        lines.pop_back();
        // remove all intersecting lines from heap
        std::vector<Line> tmp;
        for (int i = 0; i < lines.size(); i++) {
            if (intersections[filtered.back().oid].count(lines[i].oid) == 0) {
                tmp.push_back(lines[i]);
            }
        }
        lines = tmp;
        iter++;
        // resort
        std::sort(lines.begin(), lines.end());
    }
}

void Quadrangulate(
        std::vector<Line>& lines,
        Eigen::MatrixXd& V,
        Eigen::MatrixXi& F
        ) {
    int samples = 10;
    // get principal direction and center of mass
    Eigen::Vector2d d(0.0, 0.0);
    Eigen::Vector2d C(0.0, 0.0);
    for (int i = 0; i < lines.size(); i++) {
        d += lines[i].d;
        C += lines[i].ps[0];
        C += lines[i].ps[1];
    }
    d *= (1.0 / (double)lines.size());
    d.normalize();
    C *= (0.5 / (double)lines.size());
    // rearange points so start is on the negative side of principal direction
    for (int i = 0; i < lines.size(); i++) {
        if (d(0) * lines[i].d(0) + d(1) * lines[i].d(1) < 0) {
            lines[i].d = -lines[i].d;
            Eigen::Vector2d tmp = lines[i].ps[0];
            lines[i].ps[0] = lines[i].ps[1];
            lines[i].ps[1] = tmp;
        }
    }
    // intersect lines with a perpendicular line
    Eigen::Vector2d n(-d(1), d(0));
    Line perpendicular(C, n);
    // as a nasty hack we reuse the score of the line for intersection location since all lines now have good score
    for (int i = 0; i < lines.size(); i++) {
        Eigen::Vector2d X;
        IntersectLines(lines[i], perpendicular, X);
        lines[i].score = (X(0) - C(0)) * n(0) + (X(1) - C(1)) * n(1);
    }
    // sort lines by intersection point
    std::sort(lines.begin(), lines.end());
    // filter lines by minimal distance
    std::vector<Line> tmp;
    double cdist = lines[0].score;
    double mdist = 0.2;
    // add dummy line at the start
    Eigen::Vector2d nC = lines[0].C - (n * mdist);
    Line nL = Line(nC, lines[0].d, cdist - mdist);
    nL.ps.push_back(lines[0].ps[0] - mdist * n);
    nL.ps.push_back(lines[0].ps[1] - mdist * n);
    //tmp.push_back(nL);
    // add regular lines
    tmp.push_back(lines[0]);
    for (int i = 1; i < lines.size(); i++) {
        if (abs(lines[i].score - cdist) >= mdist) {
            cdist = lines[i].score;
            tmp.push_back(lines[i]);
        }
    }
    // add dummy end line
    nC = tmp.back().C + (n * mdist);
    nL = Line(nC, tmp.back().d, cdist + mdist);
    nL.ps.push_back(lines[0].ps[0] + mdist * n);
    nL.ps.push_back(lines[0].ps[1] + mdist * n);
    //tmp.push_back(nL);
    lines = tmp;
    // generate quadrangulation
    std::vector<Eigen::Vector2d> vs;
    std::vector<Eigen::Vector4i> fs;
    for (int i = 0; i < lines.size(); i++) {
        //std::cout << "lines " << lines[i].ooid << "\n";
        //vs.push_back(lines[i].ps[0]);
        //vs.push_back(lines[i].ps[1]);
        vs.push_back(lines[i].ps[0] + mdist * lines[i].d);
        for (int j = 0; j < samples; j++) {
            double alpha = (double)j / (double)(samples - 1);
            vs.push_back((1.0 - alpha) * lines[i].ps[0] + alpha * lines[i].ps[1]);
        }
        vs.push_back(lines[i].ps[1] - mdist * lines[i].d);
    }
    for (int i = 0; i < lines.size() - 1; i++) {
        int idx = i * (samples + 2);
        for (int j = 0; j < samples + 1; j++) {
            fs.push_back(Eigen::Vector4i(idx + j, idx + j + 1, idx + j + 1 + (samples + 2), idx + j + (samples + 2)));
        }
    }
    // create eigen vectors
    V = Eigen::MatrixXd(vs.size(), 2);
    for (int i = 0; i < vs.size(); i++) {
        for (int j = 0; j < 2; j++) {
            V(i, j) = vs[i](j);
        }
    }
    F = Eigen::MatrixXi(fs.size(), 4);
    for (int i = 0; i < fs.size(); i++) {
        for (int j = 0; j < 4; j++) {
            F(i, j) = fs[i](j);
        }
    }
}



//void TracingDemo() {
//    // load vertices and faces
//    std::ifstream ifs("cone_2D.obj");
//    char ch = 0;
//    std::vector<Eigen::Vector2d> verts;
//    std::vector<Eigen::Vector3i> faces;
//    while (ifs >> ch) {
//        if (ch == 'v') {
//            double x, y, z;
//            ifs >> x >> y >> z;
//            verts.push_back(Eigen::Vector2d(x, y));
//        } else {
//            int a, b, c;
//            ifs >> a >> b >> c;
//            faces.push_back(Eigen::Vector3i(a - 1, b - 1, c - 1));
//        }
//    }
//    Eigen::MatrixXd V(verts.size(), 2);
//    Eigen::MatrixXi F(faces.size(), 3);
//    double x_min = 1e6, y_min = 1e6, x_max = -1e6, y_max = -1e6;
//    for (int i = 0; i < verts.size(); i++) {
//        V(i, 0) = verts[i](0);
//        V(i, 1) = verts[i](1);
//        if (V(i, 0) < x_min) x_min = V(i, 0);
//        if (V(i, 0) > x_max) x_max = V(i, 0);
//        if (V(i, 1) < y_min) y_min = V(i, 1);
//        if (V(i, 1) > y_max) y_max = V(i, 1);
//    }
//    Eigen::Vector4d AABB(x_min, y_min, x_max, y_max);
//    for (int i = 0; i < faces.size(); i++) {
//        F(i, 0) = faces[i](0);
//        F(i, 1) = faces[i](1);
//        F(i, 2) = faces[i](2);
//    }
//    // load vector fields
//    std::ifstream ifs2("cone_field2D.field");
//    int num_entries;
//    // consume first zero
//    ifs2 >> num_entries;
//    ifs2 >> num_entries;
//    Eigen::MatrixXd z_min(num_entries, 2);
//    Eigen::MatrixXd z_max(num_entries, 2);
//    for (int i = 0; i < num_entries; i++) {
//        int dummy;
//        double x1, y1, z1, x2, y2, z2;
//        ifs2 >> dummy >> x1 >> y1 >> z1 >> x2 >> y2 >> z2;
//        if (x1 * x1 + y1 * y1 > x2 * x2 + y2 * y2) {
//            double tmpx = x1, tmpy = y1;
//            x1 = x2;
//            y1 = y2;
//            x2 = tmpx;
//            y2 = tmpy;
//        }
//        z_min(i, 0) = x1;
//        z_min(i, 1) = y1;
//        z_max(i, 0) = x2;
//        z_max(i, 1) = y2;
//    }
//    // build accelerator structure
//    std::vector<int> face_ids(F.rows());
//    for (int i = 0; i < F.rows(); i++) {
//        face_ids[i] = i;
//    }
//    Accelerator A(V, F, face_ids);
//    // trace vector fields
//	std::vector<Line> min_trace;
//	IntegrateLines(V, F, z_min, min_trace, A);
//	// filter traces by quality
//	std::vector<Line> filtered_min_trace;
//	FilterLines(V, F, min_trace, filtered_min_trace, A);
//	// quadrangulate
//	Eigen::MatrixXd qV;
//	Eigen::MatrixXi qF;
//	Quadrangulate(filtered_min_trace, qV, qF);
//	// visualize output
//	std::ofstream o("preview.svg");
//	o << "<svg viewBox=\"0 0 1000 1000\" xmlns=\"https://protect-au.mimecast.com/s/jzKWCzvknNUMRNzrlhX1Bha?domain=w3.org">\n";
//	for (size_t i = 0; i < F.rows(); i++) {
//		o << "<polygon points=\"" << V(F(i, 0), 0) * 100 + 200 << "," << V(F(i, 0), 1) * 100 + 200 << ", " << V(F(i, 1), 0) * 100 + 200 << "," << V(F(i, 1), 1) * 100 + 200 << ", " << V(F(i, 2), 0) * 100 + 200 << "," << V(F(i, 2), 1) * 100 + 200 << "\" fill=\"none\" stroke=\"black\"/>\n";
//	}
//	for (int i = 0; i < filtered_min_trace.size(); i++) {
//		Eigen::Vector4d X;
//		AABBLine(filtered_min_trace[i].C, filtered_min_trace[i].d, AABB, X);

//		o << "<line x1=\"" << X(0) * 100 + 200 << "\" y1=\"" << X(1) * 100 + 200 << "\" x2=\"" << X(2) * 100 + 200 << "\" y2=\"" << X(3) * 100 + 200 << "\" stroke=\"green\" />\n";
//	}
//	for (size_t i = 0; i < qV.rows(); i++) {
//		o << "<circle cx=\"" << qV(i, 0) * 100 + 200 << "\" cy=\"" << qV(i, 1) * 100 + 200 << "\" r=\"2\" stroke=\"blue\" fill=\"blue\" />\n";
//	}
//	for (size_t i = 0; i < qF.rows(); i++) {
//		o << "<polygon points=\"" << qV(qF(i, 0), 0) * 100 + 200 << "," << qV(qF(i, 0), 1) * 100 + 200 << ", " << qV(qF(i, 1), 0) * 100 + 200 << "," << qV(qF(i, 1), 1) * 100 + 200 << ", " << qV(qF(i, 2), 0) * 100 + 200 << "," << qV(qF(i, 2), 1) * 100 + 200 << ", " << qV(qF(i, 3), 0) * 100 + 200 << "," << qV(qF(i, 3), 1) * 100 + 200 << "\" fill=\"none\" stroke=\"red\"/>\n";
//	}
//	o << "</svg>\n";
//	o.close();
//}

#endif
