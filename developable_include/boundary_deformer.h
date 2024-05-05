#ifndef DEVELOPABLE_BOUNDARY_DEFORMER
#define DEVELOPABLE_BOUNDARY_DEFORMER

#include <arap.h>

template <class ScalarType>
class BoundaryDeformer
{

public:

    static void MatchBoundary(const std::vector<Geo::Point3<ScalarType> > &InitialEdgePos,
                              const std::vector<Geo::Point3<ScalarType> > &DeformedEdgePos,
                              const std::vector<Geo::Point3<ScalarType> > &InitialMeshPos,
                              const std::vector<std::vector<int> > &Faces,
                              std::vector<Geo::Point3<ScalarType> > &SolvedMeshPos)
    {
        Geo::ARAP<ScalarType> ArapDeformer;

        //compute the constraints
        std::map<Geo::Point3<ScalarType>,int> InitialPosMap;
        for (size_t i=0;i<InitialEdgePos.size();i++)
            InitialPosMap[InitialEdgePos[i]]=i;
        
        std::vector<int> FixedIDX;
        std::vector<Geo::Point3<ScalarType>> FixedPos;
        for (size_t i=0;i<InitialMeshPos.size();i++)
        {
            Geo::Point3<ScalarType> TestPos=InitialMeshPos[i];
            if (InitialPosMap.count(TestPos)==0)continue;

            int IndexDef=InitialPosMap[TestPos];
            FixedIDX.push_back(i);
            FixedPos.push_back(DeformedEdgePos[IndexDef]);
        }

        ArapDeformer.Init(InitialMeshPos,Faces,FixedIDX);
        ArapDeformer.IterateUntilConvergence(SolvedMeshPos,FixedPos,0.0001,10,false,false);

        //match them precisely
        for (size_t i=0;i<FixedIDX.size();i++)
        {
            int IndexF=FixedIDX[i];
            SolvedMeshPos[IndexF]=FixedPos[i];
        }
    }

};
#endif
