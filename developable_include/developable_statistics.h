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

    static void GetRulingExtremes(const std::vector<std::pair<int,int> > &EdgeIndex,
                                  std::vector<std::pair<int,int> > &RulingExtremes)
    {
        RulingExtremes.clear();
        std::vector<std::vector<int> > connectedComponents;
        FindConstraintComponents(EdgeIndex,connectedComponents);

        std::vector<Geo::Line3<ScalarType> > PerCompFittedLines;
        for (size_t i=0;i<connectedComponents.size();i++)
        {
            int IndV0=connectedComponents[i][0];
            int IndV1=connectedComponents[i].back();
            RulingExtremes.push_back(std::pair<int,int>(IndV0,IndV1));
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
