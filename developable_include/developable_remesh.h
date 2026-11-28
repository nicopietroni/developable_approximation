#ifndef DEVELOPABLE_REMESH
#define DEVELOPABLE_REMESH

#include "developable_statistics.h"
#include "line3.h"
#include <mesh_functions.h>
#include <UV_multi_patch_param.h>
#include <pos3.h>
#include <igl/triangle/triangulate.h>
#include <fitting_points.h>
#include <tangent_space_smooth.h>
#include <smooth_mesh.h>

template <class ScalarType>
class DevelopableRemesh
{
public:
    static void ReprojectBorder(std::vector<Geo::Point3<ScalarType>> &VertPos,
                                const std::vector<std::vector<int>> &Connectivity,
                                std::vector<std::pair<int, int>> &RulingEdges)
    {
        std::vector<Geo::Point3<ScalarType>> FaceNormals, VertNormals;
        Geo::ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);

        std::set<int> ExtremeSegs;
        for (size_t i = 0; i < RulingEdges.size(); i++)
        {
            int IndV0 = RulingEdges[i].first;
            int IndV1 = RulingEdges[i].second;

            ExtremeSegs.insert(IndV0);
            ExtremeSegs.insert(IndV1);
        }

        // get boundary sequences
        std::vector<std::vector<int>> NextF, NextE;
        Geo::getFFAdjacency(Connectivity, NextF, NextE);
        std::vector<std::vector<int>> BorderVIdx;
        getBorderSequncesVert(Connectivity, NextF, NextE, BorderVIdx);

        // resort border from one extreme
        for (size_t i = 0; i < BorderVIdx.size(); i++)
        {
            int starting = -1;
            for (size_t j = 0; j < BorderVIdx[i].size(); j++)
            {
                int CuccVIDX = BorderVIdx[i][j];
                if (ExtremeSegs.count(CuccVIDX) == 0)
                    continue;
                starting = j;
                break;
            }
            if (starting == -1)
                continue;
            std::rotate(BorderVIdx[i].begin(), BorderVIdx[i].begin() + starting, BorderVIdx[i].end());
        }

        // then reproejct borders
        for (size_t i = 0; i < BorderVIdx.size(); i++)
        {
            int CornIdx0 = BorderVIdx[i][0];
            if (ExtremeSegs.count(CornIdx0) == 0)
                continue;
            for (size_t j = 0; j < BorderVIdx[i].size(); j++)
            {
                int CuccVIDX = BorderVIdx[i][j];
                if (ExtremeSegs.count(CuccVIDX) > 0)
                {
                    CornIdx0 = CuccVIDX;
                    continue;
                }
                // find next
                int sizeB = BorderVIdx[i].size();
                int CornIdx1 = -1;
                for (size_t k = 0; k < sizeB; k++)
                {
                    int CuccVIDX = BorderVIdx[i][(j + k + 1) % sizeB];
                    if (ExtremeSegs.count(CuccVIDX) > 0)
                    {
                        CornIdx1 = CuccVIDX;
                        break;
                    }
                }
                if (CornIdx1 == -1)
                    continue;
                if (CornIdx0 == CornIdx1)
                    continue;

                Geo::Plane3<ScalarType> Pl;
                Geo::Point3<ScalarType> P0 = VertPos[CornIdx0];
                Geo::Point3<ScalarType> P1 = VertPos[CornIdx1];
                Geo::Point3<ScalarType> Center = (P0 + P1) / 2;
                Geo::Point3<ScalarType> AvgNorm = VertNormals[CornIdx0] + VertNormals[CornIdx1];
                AvgNorm.Normalize();
                Pl.Init((P0 + P1) / 2, AvgNorm);

                VertPos[CuccVIDX] = Pl.Project(VertPos[CuccVIDX]);
            }
        }
    }

    static void ReprojectOnRuling(std::vector<Geo::Point3<ScalarType>> &VertPos,
                                  const std::vector<std::pair<int, int>> &RulingEdges)
    {
        // reproject along best line
        std::vector<Geo::Line3<ScalarType>> FittedLines;
        DevelopableStatistics<ScalarType>::GetProjectingLine(VertPos, RulingEdges, FittedLines);
        std::vector<std::pair<int, int>> FittedSegs;
        std::set<int> ExtremeSegs;
        for (size_t i = 0; i < RulingEdges.size(); i++)
        {
            int IndV0 = RulingEdges[i].first;
            int IndV1 = RulingEdges[i].second;
            FittedSegs.push_back(std::pair<int, int>(std::min(IndV0, IndV1), std::max(IndV0, IndV1)));
            ExtremeSegs.insert(IndV0);
            ExtremeSegs.insert(IndV1);
            Geo::Point3<ScalarType> Pos0 = VertPos[IndV0];
            Geo::Point3<ScalarType> Pos1 = VertPos[IndV1];
            Geo::Line3<ScalarType> ProjLine = FittedLines[i];
            VertPos[IndV0] = ProjLine.ClosestPoint(Pos0);
            VertPos[IndV1] = ProjLine.ClosestPoint(Pos1);
        }
    }

    //    static void SmoothWithRuling(std::vector<Geo::Point3<ScalarType> > &VertPos,
    //                                 const std::vector<std::vector<int> > &Connectivity,
    //                                 std::vector<std::pair<int,int> > &RulingEdges)
    //    {

    ////        //then smooth
    ////        std::vector<bool> IsB;
    ////        Geo::getBorderVert(Connectivity,IsB);
    ////        std::vector<int> FixedVert;
    ////        if (fix_borders)
    ////        {
    ////            for (size_t i=0;i<VertPos.size();i++)
    ////                if (IsB[i])FixedVert.push_back(i);
    ////        }

    //        std::map<Geo::Point3<ScalarType>,std::vector<int>  > PosToIdx;
    //        for (size_t i=0;i<VertPos.size();i++)
    //            PosToIdx[VertPos[i]].push_back(i);

    //        std::map<Geo::Point3<ScalarType>,std::vector<int>  > PosToIdx;
    //        for (size_t i=0;i<VertPos.size();i++)
    //            PosToIdx[VertPos[i]].push_back(i);

    //        std::vector<Geo::Point3<ScalarType> > VertPosMerged=VertPos;
    //        std::vector<std::vector<int> > ConnectivityMerged=Connectivity;
    //        RemoveDuplicatedVert(VertPosMerged,ConnectivityMerged);
    //        std::map<int,std::vector<int>  > MergedToOrig;

    //        SmoothLaplacian(VertPos,Connectivity,100,
    //                        FixedVert,RulingEdges);
    //    }

    static void SmoothWithRuling(std::vector<Geo::Point3<ScalarType>> &VertPos,
                                 const std::vector<std::vector<int>> &Connectivity,
                                 std::vector<std::pair<int, int>> &RulingEdges,
                                 int smooth_steps = 10)
    {

        //        //then smooth
        //        std::vector<bool> IsB;
        //        Geo::getBorderVert(Connectivity,IsB);
        //        std::vector<int> FixedVert;
        //        if (fix_borders)
        //        {
        //            for (size_t i=0;i<VertPos.size();i++)
        //                if (IsB[i])FixedVert.push_back(i);
        //        }
        //        std::map<Geo::Point3<ScalarType>,std::vector<int>  > PosToIdx;
        //        for (size_t i=0;i<VertPos.size();i++)
        //            PosToIdx[VertPos[i]].push_back(i);

        std::vector<std::pair<int, int>> FeatureIdx;
        std::vector<std::pair<int, int>> BorderE;
        Geo::getBorderEdges(Connectivity, BorderE);
        FeatureIdx = BorderE;
        FeatureIdx.insert(FeatureIdx.end(), BorderE.begin(), BorderE.end());

        std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> FeaturePair;
        for (size_t i = 0; i < FeatureIdx.size(); i++)
        {
            int IndexV0 = FeatureIdx[i].first;
            int IndexV1 = FeatureIdx[i].second;
            Geo::Point3<ScalarType> P0 = VertPos[IndexV0];
            Geo::Point3<ScalarType> P1 = VertPos[IndexV1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> FeatPos(std::min(P0, P1),
                                                                                std::max(P0, P1));
            FeaturePair.insert(FeatPos);
        }

        std::map<Geo::Point3<ScalarType>, std::vector<int>> PosToIdx;
        for (size_t i = 0; i < VertPos.size(); i++)
            PosToIdx[VertPos[i]].push_back(i);

        std::vector<Geo::Point3<ScalarType>> VertPosMerged = VertPos;
        std::vector<std::vector<int>> ConnectivityMerged = Connectivity;
        RemoveDuplicatedVert(VertPosMerged, ConnectivityMerged);

        // remap features
        FeatureIdx.clear();
        for (size_t i = 0; i < ConnectivityMerged.size(); i++)
        {
            for (size_t j = 0; j < 3; j++)
            {
                int V0 = ConnectivityMerged[i][j];
                int V1 = ConnectivityMerged[i][(j + 1) % 3];
                Geo::Point3<ScalarType> P0 = VertPosMerged[V0];
                Geo::Point3<ScalarType> P1 = VertPosMerged[V1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> FeatPos(std::min(P0, P1),
                                                                                    std::max(P0, P1));
                if (FeaturePair.count(FeatPos) == 0)
                    continue;

                FeatureIdx.push_back(std::pair<int, int>(std::min(V0, V1),
                                                         std::max(V0, V1)));
            }
        }
        std::sort(FeatureIdx.begin(), FeatureIdx.end());
        auto last = std::unique(FeatureIdx.begin(), FeatureIdx.end());
        FeatureIdx.erase(last, FeatureIdx.end());

        std::vector<std::vector<int>> MergedToOrig(VertPosMerged.size());
        for (size_t i = 0; i < VertPosMerged.size(); i++)
        {
            Geo::Point3<ScalarType> P = VertPosMerged[i];
            MergedToOrig[i] = PosToIdx[P];
        }

        // smooths and then remap back to original
        std::vector<int> FixedVert;
        SmoothLaplacian(VertPosMerged, ConnectivityMerged, smooth_steps,
                        FixedVert, FeatureIdx);

        for (size_t i = 0; i < MergedToOrig.size(); i++)
            for (size_t j = 0; j < MergedToOrig[i].size(); j++)
            {
                int IndexOr = MergedToOrig[i][j];
                VertPos[IndexOr] = VertPosMerged[i];
            }
    }

    static bool TriangulatePoly(std::vector<Geo::Point2<ScalarType>> &VertPos,
                                std::vector<std::vector<int>> &NewFace)
    {
        // set edges
        Eigen::MatrixXi E(VertPos.size(), 2);
        for (int i = 0; i < VertPos.size(); i++)
        {
            E(i, 0) = i;
            E(i, 1) = (i + 1) % VertPos.size(); // Wrap around to the first vertex
        }

        // set vertices
        typename EigenInterface<ScalarType>::MatrixXm Vf;
        EigenInterface<ScalarType>::GetVertData(VertPos, Vf);

        typename EigenInterface<ScalarType>::MatrixXm TVf;
        Eigen::MatrixXi TF;

        igl::triangle::triangulate(Vf, E, Eigen::MatrixXd(0, 0), "pQ", TVf, TF);

        if (TVf.rows() != VertPos.size())
        {
            std::cout << "WARNING TRIANGULATION" << std::endl;
            return false;
        }

        //        // copy faces
        NewFace.clear();
        NewFace.resize(TF.rows());
        for (int i = 0; i < (int)TF.rows(); i++)
        {
            for (int j = 0; j < 3; j++)
                NewFace[i].push_back(TF(i, j));
        }
        return true;
    }

    static bool TriangulateOnlyBorder(const std::vector<Geo::Point3<ScalarType>> &VertPos,
                                      const std::vector<std::vector<int>> &Connectivity,
                                      const std::set<Geo::Point3<ScalarType>> &BorderPos,
                                      std::vector<Geo::Point3<ScalarType>> &NewVerPos,
                                      std::vector<std::vector<int>> &NewConnectivity,
                                      const std::set<Geo::Point3<ScalarType>> &SampleSet)
    {

        std::vector<Geo::Point2<ScalarType>> VertUV;
        bool param_correctly = Geo::UVParam<ScalarType>::LeastSquaresConformal(VertPos, Connectivity, VertUV);
        if (!param_correctly)
        {
            std::cout << "Error Param" << std::endl;
            return false;
        }
        Geo::Box2<ScalarType> BBUV;
        BBUV.Init(VertUV);
        if (std::isnan(BBUV.DimX()))
        {
            std::cout << "Error NaN" << std::endl;
            return false;
        }
        // get sequences of vertices
        std::vector<std::vector<int>> BorderVIdx;
        getBorderSequncesVert(Connectivity, BorderVIdx);
        if (BorderVIdx.size() != 1)
        {
            std::cout << "Error Border" << std::endl;
            return false;
        }
        // get UV of borders
        std::vector<Geo::Point2<ScalarType>> BorderUV;
        std::set<Geo::Point2<ScalarType>> BorderUVSet;
        for (size_t i = 0; i < BorderVIdx[0].size(); i++)
        {
            int IndexV = BorderVIdx[0][i];
            if (BorderPos.count(VertPos[IndexV]) == 0)
                continue;
            if (BorderUVSet.count(VertUV[IndexV]) > 0)
                continue;
            if ((SampleSet.size() > 0) && (SampleSet.count(VertPos[IndexV]) == 0))
                continue;
            // std::cout << "Added" << std::endl;
            BorderUVSet.insert(VertUV[IndexV]);
            BorderUV.push_back(VertUV[IndexV]);
            NewVerPos.push_back(VertPos[IndexV]);
        }
        // check if there are less than 4 points
        if ((SampleSet.size() > 0) && (BorderUV.size() < 4))
        {
            for (size_t i = 0; i < BorderVIdx[0].size(); i++)
            {
                int IndexV = BorderVIdx[0][i];
                if (BorderPos.count(VertPos[IndexV]) == 0)
                    continue;
                if (BorderUVSet.count(VertUV[IndexV]) > 0)
                    continue;

                BorderUVSet.insert(VertUV[IndexV]);
                BorderUV.push_back(VertUV[IndexV]);
                NewVerPos.push_back(VertPos[IndexV]);
            }
        }
        bool done_correctly = false;
        if (BorderUV.size() >= 3)
            done_correctly = TriangulatePoly(BorderUV, NewConnectivity);
        // if (!done_correctly)
        // {
        //     std::cout << "Size V:"<<BorderUV.size() << std::endl;
        //     for (size_t i=0;i<BorderUV.size();i++)
        //         std::cout << "Vert:"<<BorderUV[i].X << ","<<BorderUV[i].Y<<std::endl;
        //     std::cout << "Size F:"<<NewConnectivity.size() << std::endl;

        //     std::cout << "Error Triangulating" << std::endl;
        // }
        return done_correctly;
    }

    static bool RemeshPatchWithRuling(const std::vector<Geo::Point3<ScalarType>> &VertPos,
                                      const std::vector<std::vector<int>> &Connectivity,
                                      const std::vector<std::pair<int, int>> &RulingEdges,
                                      const std::set<Geo::Point3<ScalarType>> &BorderPos,
                                      std::vector<Geo::Point3<ScalarType>> &NewVerPos,
                                      std::vector<std::vector<int>> &NewConnectivity,
                                      std::vector<Geo::Point3<ScalarType>> &FaceNormals,
                                      std::vector<std::pair<int, int>> &RulingLines,
                                      const std::set<Geo::Point3<ScalarType>> &SampleSet,
                                      const std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> &EdgePos)
    {

        std::vector<std::vector<int>> NextF, NextE;
        Geo::getFFAdjacency(Connectivity, NextF, NextE);

        // cut along strips
        std::vector<Geo::Point3<ScalarType>> Cut_VertPos = VertPos;
        std::vector<std::vector<int>> Cut_Connectivity = Connectivity;
        SplitMeshFromEdges(Cut_VertPos, Cut_Connectivity, NextF, NextE, RulingEdges);

        // get connected components
        std::vector<std::vector<Geo::Point3<ScalarType>>> SubMeshesV;
        std::vector<std::vector<std::vector<int>>> SubMeshesF;
        std::vector<std::vector<int>> OriginalV, OriginalF;

        SplitByFFConnectedComponenent(Cut_VertPos, Cut_Connectivity,
                                      SubMeshesV, SubMeshesF,
                                      OriginalV, OriginalF);

        std::map<Geo::Point3<ScalarType>, int> VertPosMap;
        for (size_t i = 0; i < VertPos.size(); i++)
            VertPosMap[VertPos[i]] = i;

        // then for each component
        NewVerPos.clear();
        NewConnectivity.clear();
        FaceNormals.clear();
        for (size_t i = 0; i < SubMeshesF.size(); i++)
        {

            std::vector<std::vector<int>> NewFacesLoc;
            std::vector<Geo::Point3<ScalarType>> NewVertLoc;

            bool correct = TriangulateOnlyBorder(SubMeshesV[i], SubMeshesF[i], BorderPos, NewVertLoc, NewFacesLoc, SampleSet);
            if (!correct)
            {
                NewFacesLoc = SubMeshesF[i];
                NewVertLoc = SubMeshesV[i];
                std::cout << "WARNING ERROR IN TASSELLATION" << std::endl;
                std::cout << "Size Vert " << NewVertLoc.size() << std::endl;
                std::cout << "Size Faces " << NewFacesLoc.size() << std::endl;
                WriteOBJ("TestErrorRem.obj", NewVertLoc, NewFacesLoc);
                // exit(0);
                // keep the original tessellation of this component (fallback
                // above) instead of stopping the whole program
                std::cout << "keeping the original tessellation" << std::endl;
            }

            std::vector<Geo::Point3<ScalarType>> SubMeshFaceN, SubMeshVertN;
            Geo::ComputeNormals(SubMeshesV[i], SubMeshesF[i], SubMeshFaceN, SubMeshVertN);
            Geo::Point3<ScalarType> AvgN(0, 0, 0);
            for (size_t j = 0; j < SubMeshFaceN.size(); j++)
                AvgN += SubMeshFaceN[j];
            AvgN.Normalize();
            Geo::Point3<ScalarType> TargetN = AvgN;

            // Geo::Plane3<ScalarType> Pl;
            // Geo::FittingPoint<ScalarType>::FitPlaneToPointSet(NewVertLoc,Pl);

            // std::vector<Geo::Point3<ScalarType> > SubMeshFaceN,SubMeshVertN;
            // Geo::ComputeNormals(NewVertLoc,NewFacesLoc,SubMeshFaceN,SubMeshVertN);
            // Geo::Point3<ScalarType> AvgN(0,0,0);
            // for (size_t j=0;j<SubMeshFaceN.size();j++)
            //     AvgN+=SubMeshFaceN[j];
            // AvgN.Normalize();
            // Geo::Point3<ScalarType> TargetN=Pl.Direction();
            // if (Geo::Dot(TargetN,AvgN)<0)TargetN=-TargetN;

            AppendMesh<ScalarType>(NewVerPos, NewConnectivity, NewVertLoc, NewFacesLoc);

            //            Geo::Plane3<ScalarType> best_plane;
            //            Geo::FittingPoint<ScalarType>::FitPlaneToPointSet(NewVerPos,best_plane);
            //            Geo::Point3<ScalarType> NormPartition=best_plane.Direction();
            //            if (Geo::Dot(NormPartition,AvgN)<0)
            //                NormPartition=-NormPartition;

            std::vector<Geo::Point3<ScalarType>> FaceNormalsRuling(NewFacesLoc.size(), TargetN);
            FaceNormals.insert(FaceNormals.end(), FaceNormalsRuling.begin(), FaceNormalsRuling.end());
        }

        RemoveDuplicatedVert(NewVerPos, NewConnectivity);

        std::vector<std::vector<int>> NextFRem, NextERem;
        std::vector<std::pair<int, int>> SplitEdges;
        Geo::getFFAdjacency(NewConnectivity, NextFRem, NextERem);
        for (size_t i = 0; i < NewConnectivity.size(); i++)
            for (size_t j = 0; j < 3; j++)
            {
                if (NextFRem[i][j]==-1)continue;
                int IndexV0 = NewConnectivity[i][(j) % 3];
                int IndexV1 = NewConnectivity[i][(j + 1) % 3];
                Geo::Point3<ScalarType> P0 = NewVerPos[IndexV0];
                Geo::Point3<ScalarType> P1 = NewVerPos[IndexV1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> FeatPos(std::min(P0, P1),
                                                                                    std::max(P0, P1));
                if (EdgePos.count(FeatPos)==0)continue;
                SplitEdges.push_back(std::pair<int, int>(std::max(IndexV0, IndexV1), std::min(IndexV0, IndexV1)));
            }
        SplitMeshFromEdges(NewVerPos, NewConnectivity, NextFRem, NextERem, SplitEdges);
        // WriteOBJ("test_devel_remesh.obj",NewVert,NewFaces);
        return true;
    }

    static bool RemeshWithRuling(const std::vector<Geo::Point3<ScalarType>> &VertPos,
                                 const std::vector<std::vector<int>> &Connectivity,
                                 const std::vector<std::pair<int, int>> &RulingEdges,
                                 std::vector<Geo::Point3<ScalarType>> &NewVerPos,
                                 std::vector<std::vector<int>> &NewConnectivity,
                                 std::vector<Geo::Point3<ScalarType>> &FaceNormals,
                                 std::vector<Geo::Point3<ScalarType>> *UseSamples = NULL)
    //,bool cleanF = true)
    {
        std::set<Geo::Point3<ScalarType>> SampleSet;
        if (UseSamples != NULL)
            SampleSet = std::set<Geo::Point3<ScalarType>>((*UseSamples).begin(), (*UseSamples).end());

        std::set<Geo::Point3<ScalarType>> BorderPos;
        std::vector<size_t> BorderIdx;
        Geo::getBorderVert(Connectivity, BorderIdx);
        for (size_t i = 0; i < BorderIdx.size(); i++)
            BorderPos.insert(VertPos[BorderIdx[i]]);

        std::vector<std::vector<Geo::Point3<ScalarType>>> SubMeshesV;
        std::vector<std::vector<std::vector<int>>> SubMeshesF;
        std::vector<std::vector<int>> OriginalV, OriginalF;
        SplitByFFConnectedComponenent(VertPos, Connectivity,
                                      SubMeshesV, SubMeshesF,
                                      OriginalV, OriginalF);

        std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> RulingPos;
        for (size_t i = 0; i < RulingEdges.size(); i++)
        {
            int IndexV0 = RulingEdges[i].first;
            int IndexV1 = RulingEdges[i].second;
            Geo::Point3<ScalarType> Pos0 = VertPos[IndexV0];
            Geo::Point3<ScalarType> Pos1 = VertPos[IndexV1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> edgePos(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
            RulingPos.insert(edgePos);
        }

        bool allcorrect = true;
        NewVerPos.clear();
        NewConnectivity.clear();
        FaceNormals.clear();
        for (size_t i = 0; i < SubMeshesF.size(); i++)
        {
            // // disambiguate sides
            // ScalarType delta= AvgEdgeLen(SubMeshesV[i], SubMeshesF[i])*0.0001;
            // //ScalarType delta = std::numeric_limits<float>::epsilon() * (ScalarType)2;
            // int MovedNum=DesambiguateSamePosVertices<ScalarType>(SubMeshesV[i], SubMeshesF[i], delta);
            // if (MovedNum>0)
            // std::cout<<"** Moved:"<<MovedNum<<std::endl;

            std::vector<std::vector<int>> BorderVidx;
            std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> EdgePos;
            getBorderSequncesVert(SubMeshesF[i], BorderVidx);
            //assert(BorderVIdx.size() == 0);
            for (size_t j = 0; j < BorderVidx[0].size(); j++)
            {
                int size = BorderVidx[0].size();
                int IndexV0 = BorderVidx[0][(j) % size];
                int IndexV1 = BorderVidx[0][(j + 1) % size];
                Geo::Point3<ScalarType> P0 = SubMeshesV[i][IndexV0];
                Geo::Point3<ScalarType> P1 = SubMeshesV[i][IndexV1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> Key(std::min(P0, P1), std::max(P0, P1));
                EdgePos.insert(Key);
            }

            std::set<Geo::Point3<ScalarType>> RulingP;
            std::vector<std::pair<int, int>> RulingEdgesPatch;
            for (size_t j = 0; j < SubMeshesF[i].size(); j++)
                for (size_t k = 0; k < 3; k++)
                {
                    int IndexV0 = SubMeshesF[i][j][k];
                    int IndexV1 = SubMeshesF[i][j][(k + 1) % 3];
                    Geo::Point3<ScalarType> Pos0 = SubMeshesV[i][IndexV0];
                    Geo::Point3<ScalarType> Pos1 = SubMeshesV[i][IndexV1];
                    std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> edgePos(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
                    if (RulingPos.count(edgePos) == 0)
                        continue;
                    RulingP.insert(Pos0);
                    RulingP.insert(Pos1);
                    RulingEdgesPatch.push_back(std::pair<int, int>(std::min(IndexV0, IndexV1), std::max(IndexV0, IndexV1)));
                }

            // unique the vector
            std::sort(RulingEdgesPatch.begin(), RulingEdgesPatch.end());
            RulingEdgesPatch.erase(std::unique(RulingEdgesPatch.begin(), RulingEdgesPatch.end()), RulingEdgesPatch.end());

            std::vector<Geo::Point3<ScalarType>> PatchNewVerPos;
            std::vector<std::vector<int>> PatchNewConnectivity;
            std::vector<Geo::Point3<ScalarType>> PatchNormals;
            std::vector<std::pair<int, int>> RulingLinesPatches;
            allcorrect |= RemeshPatchWithRuling(SubMeshesV[i], SubMeshesF[i],
                                                RulingEdgesPatch, BorderPos,
                                                PatchNewVerPos,
                                                PatchNewConnectivity,
                                                PatchNormals,
                                                RulingLinesPatches,
                                                SampleSet, EdgePos);
            // if (cleanF)
            // {
            //     std::vector<bool> IsFix = std::vector<bool>(SubMeshesV[i].size(), true);
            //     ScalarType delta = AvgEdgeLen(SubMeshesV[i], SubMeshesF[i]) * 0.0001;
            //     for (size_t j = 0; j < SubMeshesF[i].size(); j++)
            //     {
            //         for (size_t k = 0; k < 3; k++)
            //         {
            //             int IndexV0 = SubMeshesF[i][j][k];
            //             int IndexV1 = SubMeshesF[i][j][(k + 1) % 3];
            //             Geo::Point3<ScalarType> P0 = SubMeshesV[i][IndexV0];
            //             Geo::Point3<ScalarType> P1 = SubMeshesV[i][IndexV1];
            //             if ((P0 - P1).Norm() > delta)
            //                 continue;
            //             IsFix[IndexV0] = false;
            //             IsFix[IndexV1] = false;
            //         }
            //     }
            //     std::vector<int> FixedVert;
            //     for (size_t j = 0; j < IsFix.size(); j++)
            //     {
            //         if (!IsFix[i])continue;
            //         FixedVert.push_back(j);
            //     }
            //     SmoothLaplacian<ScalarType>(SubMeshesV[i],SubMeshesF[i],10,FixedVert);
            //}
            FaceNormals.insert(FaceNormals.end(), PatchNormals.begin(), PatchNormals.end());
            AppendMesh<ScalarType>(NewVerPos, NewConnectivity, PatchNewVerPos, PatchNewConnectivity);
        }
        return true;
        // WriteOBJ("test_devel_remesh.obj",NewVerPos,NewConnectivity);
    }
};
#endif
