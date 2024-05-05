#ifndef RULING_SAMPLER_FUNCTIONS
#define RULING_SAMPLER_FUNCTIONS

#include <point2.h>
#include <box2.h>
#include <Space_Query/triangle_grid_2D.h>
#include <Space_Query/segment_grid_2D.h>
#include <mesh_functions.h>
#include <triangle2.h>
#include <segment2.h>

template <class ScalarType>
class RulingFunctions
{

public:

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

    //         // Geo::Point2<ScalarType> P3D0 = VertPos3D[IndexV0];
    //         // Geo::Point2<ScalarType> P3D1 = VertPos3D[IndexV1];
    //         // BorderSeg3D.push_back(Geo::Segment3<ScalarType>(P3D0, P3D0));
    //     }
    //     SegIndex2D.Init(BorderSeg);
    // }

    static void SampleParallelAtDir(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                    const std::vector<std::vector<int>> &Faces,
                                    const ScalarType StepSize,
                                    const Geo::Point2<ScalarType> &Dir,
                                    const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                                    const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                    const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                    std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)
    {
        Geo::Point2<ScalarType> DirTrace = Dir;
        Geo::Point2<ScalarType> DirMov = Geo::Orthogonal(DirTrace);
        DirMov.Normalize();
        DirTrace.Normalize();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        Geo::Point2<ScalarType> Center = UVBox.Center();
        ScalarType LenghtMax = UVBox.Diag() / 2;
        Geo::Point2<ScalarType> StartP = Center - DirMov * LenghtMax;
        int StepNum = ceil((LenghtMax * 2) / StepSize);

        SegmentsGroups.clear();
        for (int s = 0; s < StepNum; s++)
        {
            Geo::Point2<ScalarType> P0 = StartP - DirTrace * LenghtMax;
            Geo::Point2<ScalarType> P1 = StartP + DirTrace * LenghtMax;
            Geo::Segment2<ScalarType> Seg(P0, P1);
            SegmentsGroups.push_back(Seg);
            StartP += (DirMov * (StepSize));
        }

        //RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, SegIndex2D, TriIndex2D, SegmentsGroups);
    }

    static void SampleParallelFromSeg(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                    const std::vector<std::vector<int>> &Faces,
                                    const ScalarType StepSize,
                                    const Geo::Segment2<ScalarType> &Side,
                                    const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                                    const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                    const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                    std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)
    {
        Geo::Point2<ScalarType> DirTrace = Side.P(1)-Side.P(0);
        Geo::Point2<ScalarType> DirMov = Geo::Orthogonal(DirTrace);
        DirMov.Normalize();
        DirTrace.Normalize();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        Geo::Point2<ScalarType> Center = UVBox.Center();
        ScalarType LenghtMax = UVBox.Diag() / 2;
        Geo::Point2<ScalarType> StartP = (Side.P(0)+Side.P(1))/2;
        int StepNum = ceil((LenghtMax * 2) / StepSize);
        //move half step
        StartP+=(DirMov * (StepSize/2));
        SegmentsGroups.clear();
        for (int s = 0; s < StepNum; s++)
        {
            Geo::Point2<ScalarType> P0 = StartP - DirTrace * LenghtMax;
            Geo::Point2<ScalarType> P1 = StartP + DirTrace * LenghtMax;
            Geo::Segment2<ScalarType> Seg(P0, P1);
            SegmentsGroups.push_back(Seg);
            StartP += (DirMov * (StepSize));
        }

        //RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, SegIndex2D, TriIndex2D, SegmentsGroups);
    }

    static void InitBorderSearch(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                 const std::vector<std::vector<int>> &Faces,
                                 std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                                 Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    {
        BorderSeg.clear();
        // initialize the grid with borders
        std::vector<std::pair<int, int>> BorderE;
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
        SegIndex2D.Init(BorderSeg);
    }

    static void SplitSegBoundary(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                 const std::vector<std::vector<int>> &Faces,
                                 const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                                 const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                 const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                 std::vector<Geo::Segment2<ScalarType>> &CandidateSeg)
    {
        // initialize search data structures

        std::vector<Geo::Segment2<ScalarType>> FinalSeg;

        // std::cout<<"total "<<CandidateSeg.size()<<std::endl;
        for (size_t i = 0; i < CandidateSeg.size(); i++)
        {
            Geo::Segment2<ScalarType> test_seg = CandidateSeg[i];
            Geo::Point2<ScalarType> P0 = test_seg.P(0);
            Geo::Scale(test_seg, 1.01);

            std::vector<int> IntSegIdx;
            std::vector<Geo::Point2<ScalarType>> IntSegPos;
            SegIndex2D.InteresectSeg(BorderSeg, test_seg, IntSegIdx, IntSegPos);

            // then sort from forst to last
            // std::cout<<"Int size:"<<IntSegPos.size()<<std::endl;

            if (IntSegPos.size() == 0)
                continue;
            if ((IntSegPos.size() % 2) == 1)
                continue;
            // std::cout<<"DEDE"<<std::endl;
            // assert(IntSegPos.size()>=2);

            std::vector<std::pair<ScalarType, Geo::Point2<ScalarType>>> DistPos;
            for (size_t j = 0; j < IntSegPos.size(); j++)
            {
                ScalarType Dist = (P0 - IntSegPos[j]).Norm();
                DistPos.push_back(std::pair<ScalarType, Geo::Point2<ScalarType>>(Dist, IntSegPos[j]));
            }
            std::sort(DistPos.begin(), DistPos.end());

            for (size_t j = 0; j < DistPos.size() - 1; j++)
            {

                Geo::Point2<ScalarType> P0 = DistPos[j].second;
                Geo::Point2<ScalarType> P1 = DistPos[j + 1].second;
                Geo::Point2<ScalarType> AvgPos = (P0 + P1) / 2;
                int FacesIn;
                Geo::Point3<ScalarType> BaryCoords;
                bool IsInAvg = TriIndex2D.FirstTrianglesOverPoint(VertPosUV, Faces, AvgPos, FacesIn, BaryCoords);

                if (IsInAvg)
                    FinalSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
            }
        }
        // std::cout<<"Num Fin Seg:"<<FinalSeg.size()<<std::endl;
        CandidateSeg = FinalSeg;
    }

    static void SplitSegBoundary(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                 const std::vector<std::vector<int>> &Faces,
                                 std::vector<Geo::Segment2<ScalarType>> &CandidateSeg)
    {
        //initialize search structires
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        SplitSegBoundary(VertPosUV,Faces,BorderSeg,SegIndex2D,TriIndex2D,CandidateSeg);
    }

    static void SampleParallelAtDir(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                    const std::vector<std::vector<int>> &Faces,
                                    const ScalarType &StepSize,
                                    const Geo::Point2<ScalarType> &Dir,
                                    std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)
    {
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        SampleParallelAtDir(VertPosUV,Faces,StepSize,Dir,BorderSeg,SegIndex2D,TriIndex2D,SegmentsGroups);
        SplitSegBoundary(VertPosUV,Faces,SegmentsGroups);
    }

    static void SampleParallelFromSeg(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                    const std::vector<std::vector<int>> &Faces,
                                    const ScalarType StepSize,
                                    const Geo::Segment2<ScalarType> &Side,
                                    std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)

    {
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        SampleParallelFromSeg(VertPosUV,Faces,StepSize,Side,BorderSeg,SegIndex2D,TriIndex2D,SegmentsGroups);
        SplitSegBoundary(VertPosUV,Faces,SegmentsGroups);
    }

    static bool RemoveIntersectingStep(std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        std::vector<std::pair<int, int>> IntSeg;
        for (size_t i = 0; i < SampledSeg.size(); i++)
            IntSeg.push_back(std::pair<int, int>(0, i));

        for (size_t i = 0; i < SampledSeg.size(); i++)
        {
            for (size_t j = 0; j < SampledSeg.size(); j++)
            {
                if (i == j)
                    continue;
                ScalarType lambda;
                if (!Geo::Intersect(SampledSeg[i], SampledSeg[j], lambda))
                    continue;
                IntSeg[i].first++;
            }
        }

        std::sort(IntSeg.begin(), IntSeg.end());
        if (IntSeg.back().first == 0)
            return false;
        int to_erase = IntSeg.back().second;
        SampledSeg.erase(SampledSeg.begin() + to_erase);
        return true;
    }

    static void RemoveAllIntersecting(std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        while (RemoveIntersectingStep(SampledSeg))
        {
        }
    }
};
#endif
