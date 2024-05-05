#ifndef BOUNDARY_ALIGN_RULING_SAMPLER
#define BOUNDARY_ALIGN_RULING_SAMPLER

#include <UV_param.h>
// #include <point3.h>
#include <point2.h>
#include <box2.h>
#include "general_functions_ruling_sampler.h"
// #include <Space_Query/triangle_grid_2D.h>
// #include <Space_Query/segment_grid_2D.h>
// #include <Space_Query/triangle_grid_3D.h>

#include <mesh_functions.h>
#include <connectivity.h>
#include <segment2.h>
#include <polyline2.h>
#include "general_functions_ruling_sampler.h"
#define SAMPLESTEPS 20
#define MIN_MIDL_SAMPL 4

template <class ScalarType>
class BAlignRulingSampler
{
public:
    // static bool AlighUVEdges(std::vector<Geo::Point2<ScalarType>> &UVPos,
    //                          const std::vector<std::vector<int>> &Faces,
    //                          const std::pair<int, int> E0,
    //                          const std::pair<int, int> E1)
    // {
    //     int IndexC0 = E0.first;
    //     int IndexC1 = E0.second;
    //     int IndexC2 = E1.first;
    //     int IndexC3 = E1.second;

    //     Geo::Point2<ScalarType> MidP0 = (UVPos[IndexC0] + UVPos[IndexC1]) / 2;
    //     Geo::Point2<ScalarType> MidP1 = (UVPos[IndexC2] + UVPos[IndexC3]) / 2;
    //     Geo::Point2<ScalarType> Bary = (MidP0 + MidP1) / 2;
    //     ScalarType L0 = (UVPos[IndexC0] - UVPos[IndexC1]).Norm();
    //     ScalarType L1 = (UVPos[IndexC2] - UVPos[IndexC3]).Norm();
    //     ScalarType DistX = Area(UVPos, Faces) / ((L0 + L1) / 2);
    //     ScalarType DistY0 = L0 / 2;
    //     ScalarType DistY1 = L1 / 2;

    //     ScalarType X0 = Bary.X - DistX / 2;
    //     ScalarType X1 = Bary.X + DistX / 2;
    //     ScalarType Y0 = Bary.Y - DistY0;
    //     ScalarType Y1 = Bary.Y + DistY0;
    //     ScalarType Y2 = Bary.Y + DistY1;
    //     ScalarType Y3 = Bary.Y - DistY1;

    //     Geo::Point2<ScalarType> C0Pos(X0, Y0);
    //     Geo::Point2<ScalarType> C1Pos(X0, Y1);
    //     Geo::Point2<ScalarType> C2Pos(X1, Y2);
    //     Geo::Point2<ScalarType> C3Pos(X1, Y3);

    //     std::vector<Geo::Point3<ScalarType>> UVPos3D;
    //     for (size_t i = 0; i < UVPos.size(); i++)
    //         UVPos3D.push_back(Geo::Point3<ScalarType>(UVPos[i].X,
    //                                                   UVPos[i].Y,
    //                                                   0));

    //     std::vector<Geo::Point2<ScalarType>> FixedUV;
    //     std::vector<size_t> FixedV;
    //     std::set<size_t> FixedVSet;

    //     FixedV.push_back(IndexC0);
    //     FixedUV.push_back(C0Pos);
    //     // FixedV.push_back(IndexC1);
    //     // FixedUV.push_back(C1Pos);
    //     // FixedV.push_back(IndexC2);
    //     // FixedUV.push_back(C2Pos);
    //     // FixedV.push_back(IndexC3);
    //     // FixedUV.push_back(C3Pos);

    //     FixedVSet.insert(IndexC0);

    //     if (FixedVSet.count(IndexC1) == 0)
    //     {
    //         FixedVSet.insert(IndexC1);
    //         FixedV.push_back(IndexC1);
    //         FixedUV.push_back(C1Pos);
    //     }

    //     if (FixedVSet.count(IndexC2) == 0)
    //     {
    //         FixedVSet.insert(IndexC2);
    //         FixedV.push_back(IndexC2);
    //         FixedUV.push_back(C2Pos);
    //     }

    //     if (FixedVSet.count(IndexC3) == 0)
    //     {
    //         FixedVSet.insert(IndexC3);
    //         FixedV.push_back(IndexC3);
    //         FixedUV.push_back(C3Pos);
    //     }

    //     bool isOk = Geo::UVParam<ScalarType>::LeastSquaresConformal(UVPos3D, Faces, FixedV, FixedUV, UVPos, true);
    //     // bool isOk = Geo::UVParam<ScalarType>::Arap(UVPos3D, Faces, FixedV, FixedUV, UVPos, true);
    //     if (!isOk)
    //         return false;

    //     if (!Geo::UVUtils<ScalarType>::Bijective(UVPos, Faces))
    //         return false;
    //     return true;
    // }

    // struct SegInters
    // {
    //     int IndexS;
    //     ScalarType Alpha;

    //     SegInters()
    //     {
    //         IndexS = -1;
    //         Alpha = -1;
    //     }

    //     SegInters(int _IndexS,
    //               ScalarType _Alpha)
    //     {
    //         IndexS = _IndexS;
    //         Alpha = _Alpha;
    //     }

    //     inline bool operator==(const SegInters &S1) const
    //     {
    //         return ((IndexS == S1.IndexS) &&
    //                 (Alpha < S1.Alpha));
    //     }

    //     inline bool operator<(const SegInters &S1) const
    //     {
    //         if (IndexS == S1.IndexS)
    //             return (Alpha < S1.Alpha);
    //         return (IndexS < S1.IndexS);
    //     }
    // };

    // static bool SampleAlongY(const std::vector<Geo::Point2<ScalarType>> DefUVPos,
    //                          const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                          const Geo::Point2<ScalarType> &Origin,
    //                          const Geo::Point2<ScalarType> &Direction,
    //                          const ScalarType &MaxDist,
    //                          std::vector<int> &SegInt,
    //                          std::vector<ScalarType> &Alpha)
    // {

    //     Geo::Point2<ScalarType> P0 = Origin;
    //     Geo::Point2<ScalarType> P1 = Origin + Direction * MaxDist;
    //     Geo::Segment2<ScalarType> S0(P0, P1);

    //     std::vector<std::pair<ScalarType, SegInters>> IntersSeg;
    //     for (size_t i = 0; i < BorderSeg.size(); i++)
    //     {
    //         Geo::Segment2<ScalarType> S1 = BorderSeg[i];
    //         ScalarType CurrAlpha;
    //         if (Geo::Intersect<ScalarType>(S1, S0, CurrAlpha))
    //         {
    //             Geo::Point2<ScalarType> IntP = S1.P(0) * (CurrAlpha) + S1.P(1) * (1 - CurrAlpha);
    //             ScalarType valY = IntP.Y;
    //             SegInters SInt(i, CurrAlpha);

    //             std::pair<ScalarType, SegInters> Key(valY, SInt);
    //             IntersSeg.push_back(Key);
    //         }
    //     }
    //     std::sort(IntersSeg.begin(), IntersSeg.end());

    //     if ((IntersSeg.size() % 2) == 1)
    //         return false;

    //     SegInt.clear();
    //     Alpha.clear();
    //     for (size_t i = 0; i < IntersSeg.size(); i++)
    //     {
    //         int CurrSIDX = IntersSeg[i].second.IndexS;
    //         ScalarType CurrAlpha = IntersSeg[i].second.Alpha;
    //         SegInt.push_back(CurrSIDX);
    //         Alpha.push_back(CurrAlpha);
    //     }
    //     return true;
    // }

    // static void InitBorderSearch(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                              const std::vector<std::vector<int>> &Faces,
    //                              std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                              Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    // {
    //     BorderSeg.clear();
    //     // initialize the grid with borders
    //     std::vector<std::pair<int, int>> BorderE;
    //     Geo::getBorderEdges(Faces, BorderE);

    //     for (size_t i = 0; i < BorderE.size(); i++)
    //     {
    //         int IndexV0 = BorderE[i].first;
    //         int IndexV1 = BorderE[i].second;
    //         assert(IndexV0 >= 0);
    //         assert(IndexV1 >= 0);
    //         assert(IndexV0 < VertPosUV.size());
    //         assert(IndexV1 < VertPosUV.size());

    //         Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
    //         Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
    //         BorderSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
    //     }
    //     SegIndex2D.Init(BorderSeg);
    // }

    static void GetBorderSeg(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                             const std::vector<std::vector<int>> &Faces,
                             std::vector<std::pair<int, int>> &BorderE,
                             std::vector<Geo::Segment2<ScalarType>> &BorderSeg)
    {
        BorderE.clear();
        BorderSeg.clear();
        // initialize the grid with borders
        Geo::getBorderEdges(Faces, BorderE);

        for (size_t i = 0; i < BorderE.size(); i++)
        {
            int IndexV0 = BorderE[i].first;
            int IndexV1 = BorderE[i].second;
            assert(IndexV0 >= 0);
            assert(IndexV1 >= 0);
            assert(IndexV0 < VertPosUV.size());
            assert(IndexV1 < VertPosUV.size());

            Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
            BorderSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
        }
    }

    // static void SampleAlongY(const std::vector<Geo::Point2<ScalarType>> &DefUVPos,
    //                          const std::vector<std::vector<int>> &Faces,
    //                          const ScalarType &StepSize,
    //                          std::vector<std::pair<int, int>> &SegInt,
    //                          std::vector<ScalarType> &Alpha)
    // {
    //     SegInt.clear();
    //     Alpha.clear();
    //     // sample the BB
    //     Geo::Box2<ScalarType> UVBox;
    //     UVBox.Init(DefUVPos);
    //     UVBox.Inflate(UVBox.Diag() * 0.01);

    //     // then sample vectors along, variates along and trace along Y
    //     Geo::Point2<ScalarType> P0 = UVBox.Min;
    //     Geo::Point2<ScalarType> P1 = UVBox.Max;
    //     P1.X = P0.X;

    //     // Geo::Point2<ScalarType> StepX = P1 - P0;
    //     // StepX.Normalize();
    //     // StepX *= StepSize;

    //     ScalarType minX = UVBox.Min.X;
    //     ScalarType maxX = UVBox.Max.X;

    //     std::vector<std::pair<int, int>> BorderE;
    //     std::vector<Geo::Segment2<ScalarType>> BorderSeg;
    //     GetBorderSeg(DefUVPos, Faces, BorderE, BorderSeg);

    //     Geo::Point2<ScalarType> Origin = P0;
    //     do
    //     {
    //         Geo::Point2<ScalarType> Direction(0, 1);

    //         std::vector<int> CurrSegInt;
    //         std::vector<ScalarType> CurrAlpha;

    //         bool Sampled = SampleAlongY(DefUVPos, BorderSeg, Origin, Direction,
    //                                     UVBox.Diag(), CurrSegInt, CurrAlpha);

    //         if (Sampled)
    //         {
    //             for (size_t i = 0; i < CurrSegInt.size(); i++)
    //             {
    //                 int IndexB = CurrSegInt[i];
    //                 assert(IndexB < BorderE.size());
    //                 SegInt.push_back(BorderE[IndexB]);
    //                 Alpha.push_back(CurrAlpha[i]);
    //             }
    //         }
    //         Origin.X += StepSize;
    //     } while (Origin.X < maxX);
    // }

    // static void SampleCenterLineOnX(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                            const std::vector<std::vector<int>> &Faces,
    //                            const std::pair<int, int> &SegCorn0,
    //                            const std::pair<int, int> &SegCorn1,
    //                            )
    // {
    //     Geo::Box2<ScalarType> UVBox;
    //     UVBox.Init(DefUVPos);
    //     Geo::Point2<ScalarType> P0C0=VertPosUV[SegCorn0.first];
    //     Geo::Point2<ScalarType> P1C1=VertPosUV[SegCorn0.second];
    // }

    // static void FindEdgeSeq(const std::vector<Geo::Point2<ScalarType>> &DefPosUV,
    //                         const std::vector<std::vector<int>> &Faces,
    //                         const std::vector<int> &CornerIDX,
    //                         const std::pair<int, int> &SegCorn0,
    //                         const std::pair<int, int> &SegCorn1,
    //                         std::vector<int> &FaceIdx,
    //                         std::vector<Geo::Point3<ScalarType>> &BaryCoord)
    // {

    // }

    static void MidLine(const std::vector<Geo::Point2<ScalarType>> &DefPosUV,
                        const std::vector<std::vector<int>> &Faces,
                        const std::vector<int> &CornerIDX,
                        const std::pair<int, int> &SegCorn0,
                        const std::pair<int, int> &SegCorn1,
                        std::vector<int> &FaceIdx,
                        std::vector<Geo::Point3<ScalarType>> &BaryCoord)
    {
        FaceIdx.clear();
        BaryCoord.clear();

        Geo::TriangleSpatialIndex2D<ScalarType> TRIndex;
        TRIndex.Init(DefPosUV, Faces);

        // Geo::Box2<ScalarType> UVBox;
        // UVBox.Init(DefPosUV);
        Geo::Point2<ScalarType> P0C0 = DefPosUV[SegCorn0.first];
        Geo::Point2<ScalarType> P1C0 = DefPosUV[SegCorn0.second];
        Geo::Point2<ScalarType> Avg0 = (P0C0 + P1C0) / 2;
        Geo::Point2<ScalarType> Avg1;
        // bool found=false;
        if (CornerIDX.size() == 3)
        {
            std::vector<std::pair<int, int>> BorderE;
            std::vector<Geo::Segment2<ScalarType>> BorderSeg;
            GetBorderSeg(DefPosUV, Faces, BorderE, BorderSeg);
            Geo::SegmentSpatialIndex2D<ScalarType> SegIdx;
            SegIdx.Init(BorderSeg);
            Geo::Point2<ScalarType> Origin=Avg0;
            Geo::Point2<ScalarType> Dir=P1C0 - P0C0;
            Dir.Normalize();
            Geo::Point2<ScalarType> OrthoDir(Dir.Y, -Dir.X);
            OrthoDir.Normalize();
            Origin+=OrthoDir*0.001;
            int FirstInt; 
            SegIdx.FirstInteresect(BorderSeg,Origin,OrthoDir,FirstInt,Avg1);
        }
        else
        {
            Geo::Point2<ScalarType> P0C1 = DefPosUV[SegCorn1.first];
            Geo::Point2<ScalarType> P1C1 = DefPosUV[SegCorn1.second];
            Avg1 = (P0C1 + P1C1) / 2;
        }

        ScalarType StepDist = (Avg0 - Avg1).Norm() / SAMPLESTEPS;

        Geo::Point2<ScalarType> Dir = Avg1 - Avg0;
        Dir.Normalize();
        Dir = Dir * StepDist;
        Geo::Point2<ScalarType> CurrPos = Avg0;
        for (size_t i = 0; i < SAMPLESTEPS; i++)
        {
            int CurrFaceIdx;
            Geo::Point3<ScalarType> CurrBaryCoord;
            bool found = TRIndex.FirstTrianglesOverPoint(DefPosUV, Faces, CurrPos, CurrFaceIdx, CurrBaryCoord);
            CurrPos += Dir;

            if (!found)
                continue;
            FaceIdx.push_back(CurrFaceIdx);
            BaryCoord.push_back(CurrBaryCoord);
        }
    }

    // static bool SampleSeg(const Geo::Point2<ScalarType> &Origin,
    //                       const Geo::Point2<ScalarType> &Direction,
    //                       const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                       Geo::SegmentSpatialIndex2D<ScalarType> SegIdx,
    //                       const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                       const std::vector<std::vector<int>> &Faces,
    //                       Geo::TriangleSpatialIndex2D<ScalarType> TriIndex,
    //                       Geo::Segment2<ScalarType> &SampledSeg)
    // {
    //     //ScalarType delta=TriIndex.bbox.Diag();
    //     //move away until outside
    //     int IndexF;
    //     Geo::Point3<ScalarType> Bary;
    //     bool IsInside=TriIndex.FirstTrianglesOverPoint(VertPosUV,Faces,Origin,IndexF,Bary);

    //     if (IsInside)
    //     {
    //         Geo::Point2<ScalarType> IntPos0, IntPos1;
    //         int IndexS0, IndexS1;
    //         bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
    //         bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);
    //         if (!found0)
    //             return false;
    //         if (!found1)
    //             return false;

    //         SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
    //         return true;
    //     }
    //     else
    //     {
    //         Geo::Point2<ScalarType> IntPos0, IntPos1;
    //         int IndexS0, IndexS1;
    //         bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
    //         bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);
    //         // if (found0 && found1)
    //         // {
    //         //     if ((Origin-IntPos0).Norm()<(Origin-IntPos1).Norm())
    //         //         found1=false;
    //         //     else
    //         //         found0=false;
    //         // }
    //         if (found0)
    //         {
    //             //std::cout<<"A"<<std::endl;
    //             Geo::Point2<ScalarType> NewOrigin=IntPos0;
    //             Geo::Point2<ScalarType> Dir=Direction;
    //             Dir.Normalize();
    //             Dir=Dir*0.001;
    //             NewOrigin+=Dir;
    //             found1 =SegIdx.FirstInteresect(BorderSeg, NewOrigin, Direction, IndexS1, IntPos1);
    //             if (!found1)return false;
    //             SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
    //             return true;
    //         }
    //         if (found1)
    //         {
    //             //std::cout<<"B"<<std::endl;
    //             Geo::Point2<ScalarType> NewOrigin=IntPos1;
    //             Geo::Point2<ScalarType> Dir=-Direction;
    //             Dir.Normalize();
    //             Dir=Dir*0.001;
    //             NewOrigin+=Dir;
    //             found0 =SegIdx.FirstInteresect(BorderSeg, NewOrigin, -Direction, IndexS0, IntPos0);
    //             if (!found0)return false;
    //             SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
    //             return true;
    //         }
    //         return false;
    //     }
    // }

    // static bool RemoveIntersectingStep(std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    // {
    //     std::vector<std::pair<int, int>> IntSeg;
    //     for (size_t i = 0; i < SampledSeg.size(); i++)
    //         IntSeg.push_back(std::pair<int, int>(0, i));

    //     for (size_t i = 0; i < SampledSeg.size(); i++)
    //     {
    //         for (size_t j = 0; j < SampledSeg.size(); j++)
    //         {
    //             if (i == j)
    //                 continue;
    //             ScalarType lambda;
    //             if (!Geo::Intersect(SampledSeg[i], SampledSeg[j], lambda))
    //                 continue;
    //             IntSeg[i].first++;
    //         }
    //     }

    //     std::sort(IntSeg.begin(), IntSeg.end());
    //     if (IntSeg.back().first == 0)
    //         return false;
    //     int to_erase = IntSeg.back().second;
    //     SampledSeg.erase(SampledSeg.begin() + to_erase);
    //     return true;
    // }

    // static void RemoveAllIntersecting(std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    // {
    //     while (RemoveIntersectingStep(SampledSeg))
    //     {}
    // }

    static bool SampleSeg(const Geo::Point2<ScalarType> &Origin,
                          const Geo::Point2<ScalarType> &Direction,
                          const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                          Geo::SegmentSpatialIndex2D<ScalarType> SegIdx,
                          const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                          const std::vector<std::vector<int>> &Faces,
                          Geo::TriangleSpatialIndex2D<ScalarType> TriIndex,
                          Geo::Segment2<ScalarType> &SampledSeg)
    {
        // ScalarType delta=TriIndex.bbox.Diag();
        // move away until outside
        int IndexF;
        Geo::Point3<ScalarType> Bary;
        bool IsInside = TriIndex.FirstTrianglesOverPoint(VertPosUV, Faces, Origin, IndexF, Bary);

        if (IsInside)
        {
            Geo::Point2<ScalarType> IntPos0, IntPos1;
            int IndexS0, IndexS1;
            bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
            bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);
            if (!found0)
                return false;
            if (!found1)
                return false;

            SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
            return true;
        }
        else
        {
            Geo::Point2<ScalarType> IntPos0, IntPos1;
            int IndexS0, IndexS1;
            bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
            bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);

            if (found0)
            {
                // std::cout<<"A"<<std::endl;
                Geo::Point2<ScalarType> NewOrigin = IntPos0;
                Geo::Point2<ScalarType> Dir = Direction;
                Dir.Normalize();
                Dir = Dir * 0.001;
                NewOrigin += Dir;
                found1 = SegIdx.FirstInteresect(BorderSeg, NewOrigin, Direction, IndexS1, IntPos1);
                if (!found1)
                    return false;
                SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
                return true;
            }
            if (found1)
            {
                // std::cout<<"B"<<std::endl;
                Geo::Point2<ScalarType> NewOrigin = IntPos1;
                Geo::Point2<ScalarType> Dir = -Direction;
                Dir.Normalize();
                Dir = Dir * 0.001;
                NewOrigin += Dir;
                found0 = SegIdx.FirstInteresect(BorderSeg, NewOrigin, -Direction, IndexS0, IntPos0);
                if (!found0)
                    return false;
                SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
                return true;
            }
            return false;
        }
    }

    static void SampleSegs(const Geo::Point2<ScalarType> &Origin,
                           const Geo::Point2<ScalarType> &Direction,
                           const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                           Geo::SegmentSpatialIndex2D<ScalarType> SegIdx,
                           const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                           const std::vector<std::vector<int>> &Faces,
                           Geo::TriangleSpatialIndex2D<ScalarType> TriIndex,
                           std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        SampledSeg.clear();
        // ScalarType delta=TriIndex.bbox.Diag();
        // move away until outside
        Geo::Point2<ScalarType> NewOrigin = Origin;
        bool HasInt = true;
        do
        {
            Geo::Point2<ScalarType> IntPos;
            int IndexS;
            HasInt = SegIdx.FirstInteresect(BorderSeg, NewOrigin, Direction, IndexS, IntPos);
            if (HasInt)
            {
                NewOrigin = IntPos;
                Geo::Point2<ScalarType> Dir = Direction;
                Dir.Normalize();
                Dir = Dir * 0.001;
                NewOrigin += Dir;
            }
        } while (HasInt);

        while (true)
        {
            Geo::Point2<ScalarType> IntPos0, IntPos1;
            int IndexS0, IndexS1;
            bool found0 = SegIdx.FirstInteresect(BorderSeg, NewOrigin, -Direction, IndexS0, IntPos0);
            if (!found0)
                return;

            NewOrigin = IntPos0;
            Geo::Point2<ScalarType> Dir = -Direction;
            Dir.Normalize();
            Dir = Dir * 0.001;
            NewOrigin += Dir;
            bool found1 = SegIdx.FirstInteresect(BorderSeg, NewOrigin, -Direction, IndexS1, IntPos1);
            if (!found1)
                return;
            SampledSeg.push_back(Geo::Segment2<ScalarType>(IntPos0, IntPos1));

            NewOrigin = IntPos1;
            NewOrigin += Dir;
        }

        // if (IsInside)
        // {
        //     Geo::Point2<ScalarType> IntPos0, IntPos1;
        //     int IndexS0, IndexS1;
        //     bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
        //     bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);
        //     if (!found0)
        //         return false;
        //     if (!found1)
        //         return false;

        //     SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
        //     return true;
        // }
        // else
        // {
        //     Geo::Point2<ScalarType> IntPos0, IntPos1;
        //     int IndexS0, IndexS1;
        //     bool found0 = SegIdx.FirstInteresect(BorderSeg, Origin, Direction, IndexS0, IntPos0);
        //     bool found1 = SegIdx.FirstInteresect(BorderSeg, Origin, -Direction, IndexS1, IntPos1);
        //     // if (found0 && found1)
        //     // {
        //     //     if ((Origin-IntPos0).Norm()<(Origin-IntPos1).Norm())
        //     //         found1=false;
        //     //     else
        //     //         found0=false;
        //     // }
        //     if (found0)
        //     {
        //         //std::cout<<"A"<<std::endl;
        //         Geo::Point2<ScalarType> NewOrigin=IntPos0;
        //         Geo::Point2<ScalarType> Dir=Direction;
        //         Dir.Normalize();
        //         Dir=Dir*0.001;
        //         NewOrigin+=Dir;
        //         found1 =SegIdx.FirstInteresect(BorderSeg, NewOrigin, Direction, IndexS1, IntPos1);
        //         if (!found1)return false;
        //         SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
        //         return true;
        //     }
        //     if (found1)
        //     {
        //         //std::cout<<"B"<<std::endl;
        //         Geo::Point2<ScalarType> NewOrigin=IntPos1;
        //         Geo::Point2<ScalarType> Dir=-Direction;
        //         Dir.Normalize();
        //         Dir=Dir*0.001;
        //         NewOrigin+=Dir;
        //         found0 =SegIdx.FirstInteresect(BorderSeg, NewOrigin, -Direction, IndexS0, IntPos0);
        //         if (!found0)return false;
        //         SampledSeg = Geo::Segment2<ScalarType>(IntPos0, IntPos1);
        //         return true;
        //     }
        //     return false;
        // }
    }

public:
    static bool DeriveSegments(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                               const std::vector<std::vector<int>> &Faces,
                               const std::vector<int> &CornerIDX,
                               const std::pair<int, int> &SegCorn0,
                               const std::pair<int, int> &SegCorn1,
                               const ScalarType TargetStepSize,
                               std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        if (CornerIDX.size() < 3)
            return false;
        if (SegCorn0.first == SegCorn0.second)
            return false;
        if (SegCorn1.first == SegCorn1.second)
            return false;

        if (CornerIDX.size() == 3)
        {
            // when 3 corners should be the same
            std::pair<int, int> SegCornTest0 = SegCorn0;
            if (SegCornTest0.first < SegCornTest0.second)
                std::swap(SegCornTest0.first, SegCornTest0.second);
            std::pair<int, int> SegCornTest1 = SegCorn1;
            if (SegCornTest1.first < SegCornTest1.second)
                std::swap(SegCornTest1.first, SegCornTest1.second);
            if (SegCornTest0 != SegCornTest1)
                return false;
        }
        else
        {
            std::set<int> CorneSetTest;
            CorneSetTest.insert(SegCorn0.first);
            CorneSetTest.insert(SegCorn0.second);
            CorneSetTest.insert(SegCorn1.first);
            CorneSetTest.insert(SegCorn1.second);
            if (CorneSetTest.size() != 4)
                return false;
        }

        std::vector<Geo::Point3<ScalarType>> UVPos3D;
        for (size_t i = 0; i < VertPosUV.size(); i++)
            UVPos3D.push_back(Geo::Point3<ScalarType>(VertPosUV[i].X,
                                                      VertPosUV[i].Y,
                                                      0));

        std::vector<Geo::Point2<ScalarType>> DefUVPos;
        bool isOk = Geo::UVParam<ScalarType>::TutteEmbedding(UVPos3D, Faces, CornerIDX, DefUVPos,false);

        std::vector<int> FaceIdx;
        std::vector<Geo::Point3<ScalarType>> BaryCoord;
        MidLine(DefUVPos, Faces, CornerIDX, SegCorn0, SegCorn1, FaceIdx, BaryCoord);

        Geo::Polyline2<ScalarType> PolyMid;
        for (size_t i = 0; i < FaceIdx.size(); i++)
        {
            int IndexF = FaceIdx[i];
            Geo::Point3<ScalarType> Bary = BaryCoord[i];
            Geo::Point2<ScalarType> UV0 = VertPosUV[Faces[IndexF][0]];
            Geo::Point2<ScalarType> UV1 = VertPosUV[Faces[IndexF][1]];
            Geo::Point2<ScalarType> UV2 = VertPosUV[Faces[IndexF][2]];
            Geo::Point2<ScalarType> InterpUV = UV0 * Bary.X + UV1 * Bary.Y + UV2 * Bary.Z;
            PolyMid.Add(InterpUV);
        }
        ScalarType ThrStep = PolyMid.Lenght() / MIN_MIDL_SAMPL;
        ScalarType StepSize = std::min(TargetStepSize, ThrStep);
        PolyMid.ResampleUniform(StepSize);

        //PolyMid.Smooth(5);

        PolyMid.ComputeNormals();
        // Impose normals at extremes
        Geo::Point2<ScalarType> N0 = VertPosUV[SegCorn0.second] - VertPosUV[SegCorn0.first];
        N0.Normalize();
        /// notice the second edge must be flipped in the sense
        Geo::Point2<ScalarType> N1 = VertPosUV[SegCorn1.first] - VertPosUV[SegCorn1.second];
        N1.Normalize();
        PolyMid.PolyNorm[0] = N0;
        // if (!CornerIDX.size()!=3)
        PolyMid.PolyNorm.back() = N1;
        PolyMid.SmoothNormals(1000);

        //PolyMid.Extend(20);

        // JUST TO DEBUG ADD MIDDLE LINE
        for (size_t i = 0; i < PolyMid.PolyPos.size() - 1; i++)
        {
            SampledSeg.push_back(Geo::Segment2(PolyMid.PolyPos[i], PolyMid.PolyPos[i + 1]));
        }
        return true;

        std::vector<std::pair<int, int>> BorderE;
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        GetBorderSeg(VertPosUV, Faces, BorderE, BorderSeg);

        Geo::SegmentSpatialIndex2D<ScalarType> SegIdx;
        SegIdx.Init(BorderSeg);

        Geo::TriangleSpatialIndex2D<ScalarType> TRIndex;
        TRIndex.Init(VertPosUV, Faces);

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        for (size_t i = 0; i < PolyMid.PolyPos.size(); i++)
        {
            Geo::Point2<ScalarType> Orig = PolyMid.PolyPos[i];
            Geo::Point2<ScalarType> Dir = PolyMid.PolyNorm[i] * UVBox.Diag();

            std::vector<Geo::Segment2<ScalarType>> CurrSampledSegs;
            SampleSegs(Orig, Dir, BorderSeg, SegIdx,
                       VertPosUV, Faces, TRIndex, CurrSampledSegs);

            // Geo::Segment2<ScalarType> CurrSampledSeg;
            // bool sampled = SampleSeg(Orig, Dir, BorderSeg, SegIdx,
            //                          VertPosUV, Faces, TRIndex,
            //                          CurrSampledSeg);
            // if (sampled)
            //     SampledSeg.push_back(CurrSampledSeg);

            SampledSeg.insert(SampledSeg.end(), CurrSampledSegs.begin(), CurrSampledSegs.end());
        }
        // RemoveAllIntersecting(SampledSeg);
    }
    // bool bijective=AlighUVEdges(DefUVPos, Faces, SegCorn0, SegCorn1);
    // if (!bijective)return false;

    // std::vector<int> FaceIDx;
    // std::vector<Geo::Point3<ScalarType> > Bary;
    // SampleCenterLineOnX(DefUVPos, Faces,  SegCorn0, SegCorn1,FaceIDx, Bary);

    // std::vector<std::pair<int, int>> SegInt;
    // std::vector<ScalarType> Alpha;

    // SampleAlongY(DefUVPos, Faces, StepSize, SegInt, Alpha);

    // SampledSeg.clear();

    // assert(SampledSeg.size()%2==0);

    // for (size_t i=0;i<SegInt.size();i+=2)
    // {
    //     int IndexV0=SegInt[i].first;
    //     int IndexV1=SegInt[i].second;
    //     Geo::Point2<ScalarType> UV0_0=VertPosUV[IndexV0];
    //     Geo::Point2<ScalarType> UV0_1=VertPosUV[IndexV1];
    //     Geo::Point2<ScalarType> UVInterp_0=UV0_0*Alpha[i]+UV0_1*(1-Alpha[i]);

    //     int IndexV2=SegInt[i+1].first;
    //     int IndexV3=SegInt[i+1].second;
    //     Geo::Point2<ScalarType> UV1_0=VertPosUV[IndexV2];
    //     Geo::Point2<ScalarType> UV1_1=VertPosUV[IndexV3];
    //     Geo::Point2<ScalarType> UVInterp_1=UV1_0*Alpha[i+1]+UV1_1*(1-Alpha[i+1]);

    //     SampledSeg.push_back(Geo::Segment2(UVInterp_0,UVInterp_1));
    // }
    //}
};
#endif
