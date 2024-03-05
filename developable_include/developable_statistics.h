#ifndef DEVELOPABLE_STATISTICS
#define DEVELOPABLE_STATISTICS

#include <UV_distortion.h>
#include <color_functions.h>
#include <algorithm>
#include <numeric>
#include <box3.h>

#include <iostream>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <line3.h>
#include <fitting_points.h>
#include <math_utils.h>
//template <class ScalarType>
//class DevelopableStatistics
//{

//    ScalarType MaxTHRJacDist;
//    ScalarType MaxTHRAreaDist;
//    ScalarType MaxTHREdgeDist;
//    ScalarType MaxTHRAngleDist;
//    ScalarType MaxTHRDistanceErr;

//    std::vector<ScalarType> UVFaceTargetDirtortion;
//    std::vector<ScalarType> UVFaceSolvedDirtortion;
//    std::vector<ScalarType> VertDistanceError;
//    std::vector<Geo::Point3<ScalarType > > VertLaplacianError;
//    std::vector<ScalarType > VertLaplacianErrorNorm;

//    std::vector<Geo::Point3<ScalarType > > &TargetVertPos;
//    std::vector<Geo::Point3<ScalarType > > &SolvedVertPos;
//    std::vector<Geo::Point2<ScalarType > > &SolvedVertUV;
//    std::vector<std::vector<int> > &ConnectivityMesh;

//    ScalarType GetMaxUVDistortionVal(typename Geo::UVDistortion<ScalarType>::DistType DType)
//    {

//        switch(DType)
//        {
//        case Geo::UVDistortion<ScalarType>::AngleDist:
//            return MaxTHRAngleDist;
//            break;
//        case Geo::UVDistortion<ScalarType>::EdgeDist:
//            return MaxTHREdgeDist;
//            break;
//        case Geo::UVDistortion<ScalarType>::ScaledJacobianDist:
//            return MaxTHRJacDist;
//            break;
//        case Geo::UVDistortion<ScalarType>::AreaDist:
//            return MaxTHRAreaDist;
//            break;
//        default:
//            assert(0);
//        }
//    }

//public:
//	// Default constructor
//	// DevelopableStatistics() :
//	// TargetVertPos(/* initialize with default values */),
//	// SolvedVertPos(/* initialize with default values */),
//	// SolvedVertUV(/* initialize with default values */),
//	// ConnectivityMesh(/* initialize with default values */),
//	// MaxTHRJacDist(4),
//	// MaxTHRAreaDist(0.05),
//	// MaxTHREdgeDist(0.05),
//	// MaxTHRAngleDist(0.05),
//	// MaxTHRDistanceErr(0.05)

////    void InitUVFaceTargetDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
////    {
////        Geo::UVDistortion<ScalarType>::ComputeDistortion(SolvedVertPos,
////                                                         SolvedVertUV,
////                                                         ConnectivityMesh,
////                                                         DType,
////                                                         UVFaceTargetDirtortion);
////    }

//    void InitUVFaceSolvedDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
//    {
//        Geo::UVDistortion<ScalarType>::ComputeDistortion(SolvedVertPos,
//                                                         SolvedVertUV,
//                                                         ConnectivityMesh,
//                                                         DType,
//                                                         UVFaceSolvedDirtortion);
//    }

//    void InitVertDistanceError()
//    {
//        VertDistanceError.resize(TargetVertPos.size());
//        for (size_t i=0;i<VertDistanceError.size();i++)
//            VertDistanceError[i]=(TargetVertPos[i]-SolvedVertPos[i]).Norm();
//    }

////    void GetFaceTargetColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
////                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
////    {
////        ScalarType MaxV=GetMaxUVDistortionVal(DType);
////        InitUVFaceTargetDirtortion(DType);
////        Geo::GetColorByScalar<ScalarType>(UVFaceTargetDirtortion,MaxV,0,FaceColor);
////    }

//    void GetFaceSolvedColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
//                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
//    {
//        ScalarType MaxV=GetMaxUVDistortionVal(DType);
//        InitUVFaceSolvedDirtortion(DType);
//        Geo::GetColorByScalar<ScalarType>(UVFaceSolvedDirtortion,MaxV,0,FaceColor);
//    }

//    void GetVertColorByDistance(std::vector<Geo::Point3<ScalarType> > &VertColor)
//    {
//        Geo::Box3<ScalarType> MeshBox;
//        MeshBox.Init(TargetVertPos);
//        InitVertDistanceError();
//        ScalarType MaxDistValue=MaxTHRDistanceErr*MeshBox.Diag();
//        Geo::GetColorByScalar<ScalarType>(VertDistanceError,MaxDistValue,0,VertColor);
//    }

////    void GetVertColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &VertColor)
////    {
////        ScalarType AvgLen=AvgEdgeLen(DevApprox.TargetVertPos,DevApprox.ConnectivityTris);

////        InitVertLaplacianError();
////        ScalarType MaxLapValue=MaxTHRLapErr*AvgLen;
////        Geo::GetColorByScalar<ScalarType>(VertLaplacianErrorNorm,MaxLapValue,0,VertColor);
////    }

//    void GetFaceColorByDistance(std::vector<Geo::Point3<ScalarType> > &FaceColor)
//    {
//        std::vector<Geo::Point3<ScalarType> > VertColor;
//        GetVertColorByDistance(VertColor);
//        InterpolatePerFace(VertColor,ConnectivityMesh,FaceColor);
//    }

////    void GetFaceColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &FaceColor)
////    {
////        std::vector<Geo::Point3<ScalarType> > VertColor;
////        GetVertColorByLaplacianError(VertColor);
////        InterpolatePerFace(VertColor,DevApprox.Connectivity,FaceColor);
////    }


//    void GetStatsTargetUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
//                                    ScalarType &MaxDist,ScalarType &AVGDist,
//                                    bool Normalized=false)
//    {
//        InitUVFaceTargetDirtortion(DType);
//        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end());
//        MaxDist=(*maxElement);
//        AVGDist =0;
//        for (size_t i=0;i<UVFaceTargetDirtortion.size();i++)
//            AVGDist+=UVFaceTargetDirtortion[i];
//        AVGDist/= (ScalarType)UVFaceTargetDirtortion.size();
//        //static_cast<ScalarType>(std::accumulate(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end(), 0)) / (ScalarType)UVFaceTargetDirtortion.size();
//        if (Normalized)
//        {
//            ScalarType MaxV=GetMaxUVDistortionVal(DType);
//            MaxDist/=MaxV;
//            AVGDist/=MaxV;
//        }
//    }

//    void GetStatsSolvedUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
//                                    ScalarType &MaxDist,ScalarType &AVGDist,
//                                    bool Normalized=false)
//    {
//        InitUVFaceSolvedDirtortion(DType);
//        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end());
//        MaxDist=(*maxElement);
//        //AVGDist = static_cast<ScalarType>(std::accumulate(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end(), 0)) / (ScalarType)UVFaceSolvedDirtortion.size();
//        AVGDist =0;
//        for (size_t i=0;i<UVFaceSolvedDirtortion.size();i++)
//            AVGDist+=UVFaceSolvedDirtortion[i];
//        AVGDist/= (ScalarType)UVFaceSolvedDirtortion.size();
//        if (Normalized)
//        {
//            ScalarType MaxV=GetMaxUVDistortionVal(DType);
//            MaxDist/=MaxV;
//            AVGDist/=MaxV;
//            //std::cout<<"AVG2:"<<AVGDist<<std::endl;
//        }
//    }

//    void GetStatsVertDistance(ScalarType &MaxDist,
//                              ScalarType &AVGDist,
//                              bool Normalized=false)
//    {
//        Geo::Box3<ScalarType> MeshBox;
//        MeshBox.Init(TargetVertPos);
//        InitVertDistanceError();
//        typename std::vector<ScalarType>::iterator maxElement = std::max_element(VertDistanceError.begin(), VertDistanceError.end());
//        MaxDist=(*maxElement);
//        //AVGDist = static_cast<ScalarType>(std::accumulate(VertDistanceError.begin(), VertDistanceError.end(), 0)) / (ScalarType)VertDistanceError.size();
//        for (size_t i=0;i<VertDistanceError.size();i++)
//            AVGDist+=VertDistanceError[i];
//        AVGDist/= (ScalarType)VertDistanceError.size();
//        if (Normalized)
//        {
//            ScalarType MaxDistValue=MaxTHRDistanceErr*MeshBox.Diag();
//            MaxDist/=MaxDistValue;
//            AVGDist/=MaxDistValue;
//        }
//    }


//    DevelopableStatistics(std::vector<Geo::Point3<ScalarType > > &_TargetVertPos,
//                          std::vector<Geo::Point3<ScalarType > > &_SolvedVertPos,
//                          std::vector<Geo::Point2<ScalarType > > &_SolvedVertUV,
//                          std::vector<std::vector<int> > &_ConnectivityMesh):
//                          TargetVertPos(_TargetVertPos),
//                          SolvedVertPos(_SolvedVertPos),
//                          SolvedVertUV(_SolvedVertUV),
//                          ConnectivityMesh(_ConnectivityMesh)
//    {
//        MaxTHRJacDist=4;
//        MaxTHRAreaDist=0.05;
//        MaxTHREdgeDist=0.05;
//        MaxTHRAngleDist=0.05;
//        MaxTHRDistanceErr=0.05;
////        MaxTHRJacDist=2;
////        MaxTHRAreaDist=0.025;
////        MaxTHREdgeDist=0.025;
////        MaxTHRAngleDist=0.025;
////        MaxTHRDistanceErr=0.05;
//        //MaxTHRLapErr=0.25;

//    }

//};


template <class ScalarType>
class DevelopableStatistics
{

    static void GetFaceDevelopability(const std::vector<Geo::Point3<ScalarType> > &Vert3D,
                                      const std::vector<Geo::Point2<ScalarType> > &VertUV,
                                      const std::vector<std::vector<int> > &Faces,
                                      std::vector<ScalarType> &PerFaceDev)
    {
        typename Geo::UVDistortion<ScalarType>::DistType DType=Geo::UVDistortion<ScalarType>::EdgeDist;
        Geo::UVDistortion<ScalarType>::ComputeDistortion(Vert3D,VertUV,Faces,DType,PerFaceDev);
    }

public:


    static void GetFaceColorByDevelopability(const std::vector<Geo::Point3<ScalarType> > &Vert3D,
                                             const std::vector<Geo::Point2<ScalarType> > &VertUV,
                                             const std::vector<std::vector<int> > &Faces,
                                             std::vector<Geo::Point3<ScalarType> > &FaceColor,
                                             const ScalarType &MaxVal=0.02)
    {
        std::vector<ScalarType> PerFaceDev;
        GetFaceDevelopability(Vert3D,VertUV,Faces,PerFaceDev);
        typename std::vector<ScalarType>::iterator max_element = std::max_element(PerFaceDev.begin(), PerFaceDev.end());
        std::cout<<"Max Distortion:"<<(*max_element)<<std::endl;

        //then trim by the max value
        Geo::Trim(PerFaceDev,MaxVal);
        Geo::GetColorByScalar<ScalarType>(PerFaceDev,MaxVal,0,FaceColor);
    }

    static void GetFaceColorByDistance(const std::vector<Geo::Point3<ScalarType> > &TargetPos,
                                       const std::vector<Geo::Point3<ScalarType> > &DeformedPos,
                                       std::vector<Geo::Point3<ScalarType> > &FaceColor,
                                       const ScalarType &MaxVal=0.05)
    {
        assert(TargetPos.size()==DeformedPos.size());
        Geo::Box3<ScalarType> BB;
        BB.Init(TargetPos);
        ScalarType MaxAbs=BB.Diag()*MaxVal;

        std::vector<ScalarType> Distances;
        for (size_t i=0;i<TargetPos.size();i++)
            Distances.push_back((TargetPos[i]-DeformedPos[i]).Norm());

        Trim(Distances,MaxAbs);
        Geo::GetColorByScalar<ScalarType>(Distances,MaxAbs,0,FaceColor);
    }

    //    static void FindConstraintComponents(const std::vector<std::pair<int,int> > &EdgeIndex,
    //                                          std::vector<std::vector<int> > &connectedComponents)
    //    {
    //        // Create an adjacency list representation of the graph
    //        std::unordered_map<int, std::vector<int>> adjList;
    //        for (auto& edge : EdgeIndex) {
    //            adjList[edge.first].push_back(edge.second);
    //            adjList[edge.second].push_back(edge.first);
    //        }

    //        // Initialize visited set and connected components vector
    //        std::unordered_set<int> visited;
    //        connectedComponents.clear();

    //        // BFS to find connected components
    //        for (auto& edge : EdgeIndex) {
    //            if (visited.find(edge.first) == visited.end()) {
    //                std::vector<int> connectedComponent;
    //                std::queue<int> q;
    //                q.push(edge.first);
    //                visited.insert(edge.first);

    //                while (!q.empty()) {
    //                    int node = q.front();
    //                    q.pop();
    //                    connectedComponent.push_back(node);

    //                    for (int neighbor : adjList[node]) {
    //                        if (visited.find(neighbor) == visited.end()) {
    //                            q.push(neighbor);
    //                            visited.insert(neighbor);
    //                        }
    //                    }
    //                }
    //                connectedComponents.push_back(connectedComponent);
    //            }
    //        }

    //    }

    //    static void FindConstraintComponents(const std::vector<std::pair<int,int> > &EdgeIndex,
    //                                          std::vector<std::vector<int> > &connectedComponents)
    //    {
    //        // Create an adjacency list representation of the graph
    //        std::unordered_map<int, std::vector<int>> adjList;
    //        for (auto& edge : EdgeIndex) {
    //            adjList[edge.first].push_back(edge.second);
    //            adjList[edge.second].push_back(edge.first);
    //        }

    //        // Initialize visited set and connected components vector
    //        std::unordered_set<int> visited;
    //        connectedComponents.clear();

    //        // BFS to find connected components
    //        for (auto& edge : EdgeIndex) {
    //            if (visited.find(edge.first) == visited.end()) {
    //                std::vector<int> connectedComponent;
    //                std::queue<int> q;
    //                q.push(edge.first);
    //                visited.insert(edge.first);

    //                while (!q.empty()) {
    //                    int node = q.front();
    //                    q.pop();
    //                    connectedComponent.push_back(node);

    //                    for (int neighbor : adjList[node]) {
    //                        if (visited.find(neighbor) == visited.end()) {
    //                            q.push(neighbor);
    //                            visited.insert(neighbor);
    //                        }
    //                    }
    //                }
    //                connectedComponents.push_back(connectedComponent);
    //            }
    //        }

    //    }

    static void FindConstraintComponents(const std::vector<std::pair<int,int> > &EdgeIndex,
                                         std::vector<std::vector<int> > &connectedComponents)
    {
        int MaxIdx=0;
        std::vector<int> Nodes;
        for (size_t i=0;i<EdgeIndex.size();i++)
        {
            MaxIdx=std::max(MaxIdx,EdgeIndex[i].first);
            MaxIdx=std::max(MaxIdx,EdgeIndex[i].second);
            Nodes.push_back(EdgeIndex[i].first);
            Nodes.push_back(EdgeIndex[i].second);
        }
        std::sort(Nodes.begin(), Nodes.end());
        Nodes.erase(std::unique(Nodes.begin(), Nodes.end()), Nodes.end());

        std::vector<std::vector<int> > Adj;
        Adj.resize(MaxIdx+1);
        for (size_t i=0;i<EdgeIndex.size();i++)
        {
            int IndexV0=EdgeIndex[i].first;
            int IndexV1=EdgeIndex[i].second;
            Adj[IndexV0].push_back(IndexV1);
            Adj[IndexV1].push_back(IndexV0);
        }

        std::vector<bool> visited(MaxIdx+1,false);
        connectedComponents.clear();

        for (size_t i=0;i<Nodes.size();i++)
        {
            int IndexV=Nodes[i];
            if (visited[IndexV])continue;

            //search for endpoints
            if (Adj[IndexV].size()!=1)continue;

            connectedComponents.resize(connectedComponents.size()+1);
            connectedComponents.back().push_back(IndexV);

            //then connect
            bool has_connected=false;
            do{
                int CurrV=connectedComponents.back().back();
                visited[CurrV]=true;
                has_connected=false;
                for (size_t j=0;j<Nodes.size();j++)
                {
                    int TestV=Nodes[j];
                    if (visited[TestV])continue;
                    for (size_t k=0;k<Adj[TestV].size();k++)
                    {
                        if(Adj[TestV][k]!=CurrV)continue;
                        has_connected=true;
                        break;
                    }
                    if (has_connected)
                    {
                        connectedComponents.back().push_back(TestV);
                        break;
                    }
                }
            }while (has_connected);
        }

    }

    static void GetProjectingLine(const std::vector<Geo::Point3<ScalarType> > &Pos,
                                  const std::vector<std::pair<int,int> > &EdgeIndex,
                                  std::vector<Geo::Line3<ScalarType> > &FittedLines)
    {
        FittedLines.clear();
        std::vector<std::vector<int> > connectedComponents;
        FindConstraintComponents(EdgeIndex,connectedComponents);

        std::vector<Geo::Line3<ScalarType> > PerCompFittedLines;
        for (size_t i=0;i<connectedComponents.size();i++)
        {
            int IndV0=connectedComponents[i][0];
            int IndV1=connectedComponents[i].back();
            Geo::Point3<ScalarType> P0=Pos[IndV0];
            Geo::Point3<ScalarType> P1=Pos[IndV1];
            Geo::Line3<ScalarType> FitLine;
            FitLine.Origin()=P0;
            Geo::Point3<ScalarType> Dir=(P1-P0);
            Dir.Normalize();
            FitLine.Direction()=Dir;
            PerCompFittedLines.push_back(FitLine);
        }

        std::vector<int> VertComponent(Pos.size(),-1);
        for (size_t i=0;i<connectedComponents.size();i++)
            for (size_t j=0;j<connectedComponents[i].size();j++)
            {
                int IndexV=connectedComponents[i][j];
                assert(VertComponent[IndexV]==-1);
                VertComponent[IndexV]=i;
            }


        for (size_t i=0;i<EdgeIndex.size();i++)
        {
            int IndexV0=EdgeIndex[i].first;
            int IndexV1=EdgeIndex[i].second;
            Geo::Point3<ScalarType> P0=Pos[IndexV0];
            Geo::Point3<ScalarType> P1=Pos[IndexV1];
            int IndexComp0=VertComponent[IndexV0];
            int IndexComp1=VertComponent[IndexV1];
            assert(IndexComp0==IndexComp1);
            assert(IndexComp0!=-1);
            Geo::Line3<ScalarType> FitLine=PerCompFittedLines[IndexComp0];
            FittedLines.push_back(FitLine);
        }
    }

    static void GetColorByStraightness(const std::vector<Geo::Point3<ScalarType> > &Pos,
                                       const std::vector<std::pair<int,int> > &EdgeIndex,
                                       std::vector<Geo::Point3<ScalarType> > &EdgeColor,
                                       const ScalarType &MaxVal=0.000001)
    {

        //        std::vector<std::vector<int> > connectedComponents;
        //        FindConstraintComponents(EdgeIndex,connectedComponents);

        //        std::vector<Geo::Line3<ScalarType> > FittedLines;
        //        for (size_t i=0;i<connectedComponents.size();i++)
        //        {
        ////            std::vector<Geo::Point3<ScalarType> > FitPos3D;
        ////            for (size_t j=0;j<connectedComponents[i].size();j++)
        ////            {
        ////                int IndexV=connectedComponents[i][j];
        ////                assert(IndexV>=0);
        ////                assert(IndexV<Pos.size());
        ////                FitPos3D.push_back(Pos[IndexV]);
        ////            }
        ////            Geo::Line3<ScalarType> FitLine;
        ////           bool has_fit=Geo::FittingPoint<ScalarType>::FitLineToPointSet(FitPos3D,FitLine);
        ////            assert(has_fit);
        //            int IndV0=connectedComponents[i][0];
        //            int IndV1=connectedComponents[i].back();
        //            Geo::Point3<ScalarType> P0=Pos[IndV0];
        //            Geo::Point3<ScalarType> P1=Pos[IndV1];
        //            Geo::Line3<ScalarType> FitLine;
        //            FitLine.Origin()=P0;
        //            Geo::Point3<ScalarType> Dir=(P1-P0);
        //            Dir.Normalize();
        //            FitLine.Direction()=Dir;
        //            FittedLines.push_back(FitLine);
        //        }

        //        std::vector<int> VertComponent(Pos.size(),-1);
        //        for (size_t i=0;i<connectedComponents.size();i++)
        //            for (size_t j=0;j<connectedComponents[i].size();j++)
        //            {
        //                int IndexV=connectedComponents[i][j];
        //                assert(VertComponent[IndexV]==-1);
        //                VertComponent[IndexV]=i;
        //            }

        std::vector<Geo::Line3<ScalarType> > FittedLines;
        GetProjectingLine(Pos,EdgeIndex,FittedLines);

        Geo::Box3<ScalarType> BB;
        BB.Init(Pos);
        ScalarType MaxAbs=BB.Diag()*MaxVal;

        //then compute distance
        std::vector<ScalarType> Distances;
        ScalarType MaxD=0;
        for (size_t i=0;i<EdgeIndex.size();i++)
        {
            int IndexV0=EdgeIndex[i].first;
            int IndexV1=EdgeIndex[i].second;
            Geo::Point3<ScalarType> P0=Pos[IndexV0];
            Geo::Point3<ScalarType> P1=Pos[IndexV1];
            Geo::Line3<ScalarType> FitLine=FittedLines[i];
            //            int IndexComp0=VertComponent[IndexV0];
            //            int IndexComp1=VertComponent[IndexV1];
            //            assert(IndexComp0==IndexComp1);
            //            assert(IndexComp0!=-1);
            //            Geo::Line3<ScalarType> FitLine=FittedLines[IndexComp0];
            ScalarType D0=FitLine.Distance(P0);
            ScalarType D1=FitLine.Distance(P1);
            ScalarType CurrD=std::max(D0,D1);
            MaxD=std::max(CurrD,MaxD);
            /*
            std::cout<<"Dist:"<<CurrD<<std::endl;
            std::cout<<"MaxA:"<<MaxAbs<<std::endl;*/

            Distances.push_back(CurrD);
        }
        Geo::Trim(Distances,MaxAbs);
        Geo::GetColorByScalar<ScalarType>(Distances,MaxAbs,0,EdgeColor);
        std::cout<<"Max Distance:"<<MaxD<<std::endl;
        std::cout<<"Equal to "<<MaxD/BB.Diag()<<" of bounding box diagonal"<<std::endl;

        //Geo::GetColorByScalar<ScalarType>(Distances,EdgeColor);
    }

};
#endif
