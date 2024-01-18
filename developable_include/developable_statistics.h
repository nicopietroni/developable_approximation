#ifndef DEVELOPABLE_STATISTICS
#define DEVELOPABLE_STATISTICS

#include <UV_distortion.h>
#include <color_functions.h>
#include "developable_approximation.h"
//#include "laplacian_solve.h"
#include "mesh_functions.h"
#include <algorithm>
#include <numeric>

template <class ScalarType>
class DevelopableStatistics
{

    ScalarType MaxTHRJacDist;
    ScalarType MaxTHRAreaDist;
    ScalarType MaxTHREdgeDist;
    ScalarType MaxTHRAngleDist;
    ScalarType MaxTHRDistanceErr;

    std::vector<ScalarType> UVFaceTargetDirtortion;
    std::vector<ScalarType> UVFaceSolvedDirtortion;
    std::vector<ScalarType> VertDistanceError;
    std::vector<Geo::Point3<ScalarType > > VertLaplacianError;
    std::vector<ScalarType > VertLaplacianErrorNorm;

    std::vector<Geo::Point3<ScalarType > > &TargetVertPos;
    std::vector<Geo::Point3<ScalarType > > &SolvedVertPos;
    std::vector<Geo::Point2<ScalarType > > &SolvedVertUV;
    std::vector<std::vector<int> > &ConnectivityMesh;

    ScalarType GetMaxUVDistortionVal(typename Geo::UVDistortion<ScalarType>::DistType DType)
    {

        switch(DType)
        {
        case Geo::UVDistortion<ScalarType>::AngleDist:
            return MaxTHRAngleDist;
            break;
        case Geo::UVDistortion<ScalarType>::EdgeDist:
            return MaxTHREdgeDist;
            break;
        case Geo::UVDistortion<ScalarType>::ScaledJacobianDist:
            return MaxTHRJacDist;
            break;
        case Geo::UVDistortion<ScalarType>::AreaDist:
            return MaxTHRAreaDist;
            break;
        default:
            assert(0);
        }
    }

public:
	// Default constructor
	// DevelopableStatistics() :
	// TargetVertPos(/* initialize with default values */),
	// SolvedVertPos(/* initialize with default values */),
	// SolvedVertUV(/* initialize with default values */),
	// ConnectivityMesh(/* initialize with default values */),
	// MaxTHRJacDist(4),
	// MaxTHRAreaDist(0.05),
	// MaxTHREdgeDist(0.05),
	// MaxTHRAngleDist(0.05),
	// MaxTHRDistanceErr(0.05)

//    void InitUVFaceTargetDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
//    {
//        Geo::UVDistortion<ScalarType>::ComputeDistortion(SolvedVertPos,
//                                                         SolvedVertUV,
//                                                         ConnectivityMesh,
//                                                         DType,
//                                                         UVFaceTargetDirtortion);
//    }

    void InitUVFaceSolvedDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        Geo::UVDistortion<ScalarType>::ComputeDistortion(SolvedVertPos,
                                                         SolvedVertUV,
                                                         ConnectivityMesh,
                                                         DType,
                                                         UVFaceSolvedDirtortion);
    }

    void InitVertDistanceError()
    {
        VertDistanceError.resize(TargetVertPos.size());
        for (size_t i=0;i<VertDistanceError.size();i++)
            VertDistanceError[i]=(TargetVertPos[i]-SolvedVertPos[i]).Norm();
    }

//    void GetFaceTargetColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
//                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
//    {
//        ScalarType MaxV=GetMaxUVDistortionVal(DType);
//        InitUVFaceTargetDirtortion(DType);
//        Geo::GetColorByScalar<ScalarType>(UVFaceTargetDirtortion,MaxV,0,FaceColor);
//    }

    void GetFaceSolvedColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        ScalarType MaxV=GetMaxUVDistortionVal(DType);
        InitUVFaceSolvedDirtortion(DType);
        Geo::GetColorByScalar<ScalarType>(UVFaceSolvedDirtortion,MaxV,0,FaceColor);
    }

    void GetVertColorByDistance(std::vector<Geo::Point3<ScalarType> > &VertColor)
    {
        Geo::Box3<ScalarType> MeshBox;
        MeshBox.Init(TargetVertPos);
        InitVertDistanceError();
        ScalarType MaxDistValue=MaxTHRDistanceErr*MeshBox.Diag();
        Geo::GetColorByScalar<ScalarType>(VertDistanceError,MaxDistValue,0,VertColor);
    }

//    void GetVertColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &VertColor)
//    {
//        ScalarType AvgLen=AvgEdgeLen(DevApprox.TargetVertPos,DevApprox.ConnectivityTris);

//        InitVertLaplacianError();
//        ScalarType MaxLapValue=MaxTHRLapErr*AvgLen;
//        Geo::GetColorByScalar<ScalarType>(VertLaplacianErrorNorm,MaxLapValue,0,VertColor);
//    }

    void GetFaceColorByDistance(std::vector<Geo::Point3<ScalarType> > &FaceColor)
    {
        std::vector<Geo::Point3<ScalarType> > VertColor;
        GetVertColorByDistance(VertColor);
        InterpolatePerFace(VertColor,ConnectivityMesh,FaceColor);
    }

//    void GetFaceColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &FaceColor)
//    {
//        std::vector<Geo::Point3<ScalarType> > VertColor;
//        GetVertColorByLaplacianError(VertColor);
//        InterpolatePerFace(VertColor,DevApprox.Connectivity,FaceColor);
//    }


    void GetStatsTargetUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
                                    ScalarType &MaxDist,ScalarType &AVGDist,
                                    bool Normalized=false)
    {
        InitUVFaceTargetDirtortion(DType);
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end());
        MaxDist=(*maxElement);
        AVGDist =0;
        for (size_t i=0;i<UVFaceTargetDirtortion.size();i++)
            AVGDist+=UVFaceTargetDirtortion[i];
        AVGDist/= (ScalarType)UVFaceTargetDirtortion.size();
        //static_cast<ScalarType>(std::accumulate(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end(), 0)) / (ScalarType)UVFaceTargetDirtortion.size();
        if (Normalized)
        {
            ScalarType MaxV=GetMaxUVDistortionVal(DType);
            MaxDist/=MaxV;
            AVGDist/=MaxV;
        }
    }

    void GetStatsSolvedUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
                                    ScalarType &MaxDist,ScalarType &AVGDist,
                                    bool Normalized=false)
    {
        InitUVFaceSolvedDirtortion(DType);
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end());
        MaxDist=(*maxElement);
        //AVGDist = static_cast<ScalarType>(std::accumulate(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end(), 0)) / (ScalarType)UVFaceSolvedDirtortion.size();
        AVGDist =0;
        for (size_t i=0;i<UVFaceSolvedDirtortion.size();i++)
            AVGDist+=UVFaceSolvedDirtortion[i];
        AVGDist/= (ScalarType)UVFaceSolvedDirtortion.size();
        if (Normalized)
        {
            ScalarType MaxV=GetMaxUVDistortionVal(DType);
            MaxDist/=MaxV;
            AVGDist/=MaxV;
            //std::cout<<"AVG2:"<<AVGDist<<std::endl;
        }
    }

    void GetStatsVertDistance(ScalarType &MaxDist,
                              ScalarType &AVGDist,
                              bool Normalized=false)
    {
        Geo::Box3<ScalarType> MeshBox;
        MeshBox.Init(TargetVertPos);
        InitVertDistanceError();
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(VertDistanceError.begin(), VertDistanceError.end());
        MaxDist=(*maxElement);
        //AVGDist = static_cast<ScalarType>(std::accumulate(VertDistanceError.begin(), VertDistanceError.end(), 0)) / (ScalarType)VertDistanceError.size();
        for (size_t i=0;i<VertDistanceError.size();i++)
            AVGDist+=VertDistanceError[i];
        AVGDist/= (ScalarType)VertDistanceError.size();
        if (Normalized)
        {
            ScalarType MaxDistValue=MaxTHRDistanceErr*MeshBox.Diag();
            MaxDist/=MaxDistValue;
            AVGDist/=MaxDistValue;
        }
    }


    DevelopableStatistics(std::vector<Geo::Point3<ScalarType > > &_TargetVertPos,
                          std::vector<Geo::Point3<ScalarType > > &_SolvedVertPos,
                          std::vector<Geo::Point2<ScalarType > > &_SolvedVertUV,
                          std::vector<std::vector<int> > &_ConnectivityMesh):
                          TargetVertPos(_TargetVertPos),
                          SolvedVertPos(_SolvedVertPos),
                          SolvedVertUV(_SolvedVertUV),
                          ConnectivityMesh(_ConnectivityMesh)
    {
        MaxTHRJacDist=4;
        MaxTHRAreaDist=0.05;
        MaxTHREdgeDist=0.05;
        MaxTHRAngleDist=0.05;
        MaxTHRDistanceErr=0.05;
//        MaxTHRJacDist=2;
//        MaxTHRAreaDist=0.025;
//        MaxTHREdgeDist=0.025;
//        MaxTHRAngleDist=0.025;
//        MaxTHRDistanceErr=0.05;
        //MaxTHRLapErr=0.25;

    }

};

#endif
