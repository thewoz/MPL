/*
 * GNU GENERAL PUBLIC LICENSE
 *
 * Copyright (C) 2017-2026
 * Created by Leonardo Parisi (leonardo.parisi[at]gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef _H_MPL_CLUSTER_CLUSTERING_H_
#define _H_MPL_CLUSTER_CLUSTERING_H_

#include <cstdlib>
#include <cstdio>

#include <vector>
#include <cassert>
#include <deque>

#include <opencv2/opencv.hpp>

#include <mpl/math/distance.hpp>



//*****************************************************************************/
// mpl::clustering
//*****************************************************************************/
namespace mpl::clustering {
  
  constexpr auto defaultOp = [](auto const & a, auto const & b){ return cv::norm(a - b); };

  //*****************************************************************************/
  //  connectedComponents() - clusterizzo in base alla distanza
  //*****************************************************************************/
  template <typename T, typename Op = decltype(defaultOp)>
  // [USO] MPL: clustering.hpp | COBBS: clustering.cpp(2), cells4x.cpp, cells4xLineage.cpp
  void connectedComponents(const T & data, double maxDist, std::vector<std::vector<std::size_t>> & clusters, int minClusterSize = 0, Op op = defaultOp) {
    
    clusters.clear();
    
    std::vector<bool> isTaken(data.size(), false);
    
    // ciclo su tutti i punti 3D
    for(std::size_t i=0; i<data.size(); ++i) {
      
      // se il punto non e' stato ancora preso
      if(!isTaken[i]) {
        
        isTaken[i] = true;
                
        std::vector<std::size_t> tmpCluster;
        
        tmpCluster.push_back(i);
        
        // ciclo su i punti che fanno parte del cluster
        for(std::size_t j=0; j<tmpCluster.size(); ++j) {
          
          // ciclo su tutti i punti del set iniziale
          for(std::size_t k=0; k<data.size(); ++k) {
            
            // se il punto non e' stato ancora preso
            if(!isTaken[k]) {
              
              // mi calcolo la distanza tra i punti
              double dist = op(data[tmpCluster[j]], data[k]);
              
              // mi sta abbastanza vicino
              if(dist <= maxDist) {
                
                // assegno lo stesso cluster id
                isTaken[k] = true;
                
                // aggiungo il punto al cluster
                tmpCluster.push_back(k);
                
              }
              
            }
            
          }
          
        }
        
        if((int)tmpCluster.size() >= minClusterSize)
          clusters.push_back(tmpCluster);
        
      }
      
    }
    
  }
  
  //*****************************************************************************/
  //  connectedComponentsMedianFirstNN() - clusterizzo in base alla distanza mediana del primo vicino
  //*****************************************************************************/
  template <typename T, typename Op = decltype(defaultOp)>
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  void connectedComponentsMedianFirstNN(const T & data, std::vector<std::vector<std::size_t>> & clusters, double factor = 1.0, int minClusterSize = 0, Op op = defaultOp) {
    
    double NNDistance = mpl::distance::medianFirstNNDistance(data, op);
    
    double maxDist = NNDistance * factor;
    
    return mpl::clustering::connectedComponents(data, maxDist, clusters, minClusterSize, op);
    
  }
  
  //*****************************************************************************/
  //  kmeans
  //*****************************************************************************/
  // [USO] MPL: clustering.hpp(2)
  inline void kmeans(const cv::Mat & points, int howMany, std::vector<std::vector<std::size_t>> & clusters, cv::KmeansFlags flags = cv::KMEANS_RANDOM_CENTERS, int attempts = 100) {
    
    clusters.clear();

    cv::Mat labels; cv::Mat centers;
    
    if(points.rows < howMany) {
      { fprintf(stderr, "mpl::clustering::kmeans() error: points.rows must be >= howMany\n"); abort(); }
    }
    
    cv::kmeans(points, howMany, labels, cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 0.1), attempts, flags);
    
    clusters.resize((size_t)howMany);
    
    for(int i=0; i<labels.rows; i++){
      int c = labels.at<int>(i,0);
      clusters[(size_t)c].push_back((size_t)i);
    }

  }

  //*****************************************************************************/
  // gmm()
  //
  // Applica un Gaussian Mixture Model (EM) ai punti in input e assegna
  // ciascun punto al cluster con probabilità a posteriori massima.
  //
  //*****************************************************************************/
  // [USO] MPL: clustering.hpp
  inline void gmm(const cv::Mat & points, int howMany, std::vector<std::vector<std::size_t>> & clusters) {
             
    clusters.clear();

    cv::Ptr<cv::ml::EM> model = cv::ml::EM::create();
    model->setClustersNumber(howMany);
    model->setCovarianceMatrixType(cv::ml::EM::COV_MAT_DIAGONAL);
    model->setTermCriteria(cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 100, 0.1));

    if(!model->trainEM(points)) {
      fprintf(stderr, "mpl::clustering::gmm() - error\n");
      abort();
    }

    clusters.resize((size_t)howMany);

    for(int i = 0; i < points.rows; ++i) {
      
      cv::Mat probs;
      model->predict2(points.row(i), probs);

      cv::Point maxLoc;
      cv::minMaxLoc(probs, nullptr, nullptr, nullptr, &maxLoc);

      int c = (probs.rows == 1) ? maxLoc.x : maxLoc.y;
      clusters[(size_t)c].push_back((size_t)i);
      
    }
    
  }

  //*****************************************************************************/
  // mahalanobis()
  //
  // Seleziona i punti che si trovano entro una certa soglia di distanza
  // di Mahalanobis dal centro del dataset.
  //
  //*****************************************************************************/
  // [USO] MPL: mvee.hpp
  inline void mahalanobis(const cv::Mat & points, float threshold, std::vector<std::size_t> & cluster) {
      
    cluster.clear();
    if(points.rows < 2) return;

    cv::Mat mean, covar;
    cv::calcCovarMatrix(points, covar, mean, cv::COVAR_NORMAL | cv::COVAR_ROWS, CV_32F);

    covar = covar / float(points.rows - 1);
    covar += cv::Mat::eye(covar.size(), covar.type()) * 1e-6f;

    cv::Mat invCovar;
    cv::invert(covar, invCovar, cv::DECOMP_SVD);

    for(int i=0; i<points.rows; ++i) {
      cv::Mat diff = points.row(i) - mean;
      cv::Mat tmp = diff * invCovar * diff.t();
      float d2 = tmp.at<float>(0,0);
      if(d2 <= threshold)
        cluster.push_back((size_t)i);
    }
    
  }


  //*****************************************************************************/
  // nearestNeighbor()
  //
  // Seleziona i punti la cui distanza dal nearest neighbor più vicino
  // è inferiore a una soglia calcolata come:
  //
  //   threshold = mean(nearest_neighbor_distance) * scale
  //
  //*****************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  inline void nearestNeighbor(const cv::Mat & points, float scale, std::vector<std::size_t> & cluster) {

    cluster.clear();

    cv::flann::Index flannIndex(points, cv::flann::LinearIndexParams());

    // Prepara matrici per indici e distanze
    cv::Mat indices(points.rows, 2, CV_32S);
    cv::Mat dists(  points.rows, 2, CV_32F);

    // kNN search
    flannIndex.knnSearch(points, indices, dists, 2, cv::flann::SearchParams());

    // mi calcolo la media delle distanze
    std::vector<float> nnDist((size_t)points.rows);
    double sum = 0.0;
    for(int i = 0; i < points.rows; ++i) {
      float d = dists.at<float>(i,1); // distanza al quadrato
      nnDist[(size_t)i] = d;
      sum += d;
    }

    // mi calcolo la distanza media
    float meanDist = (float)(sum / points.rows);

    // mi calcolo la soglia
    float threshold = meanDist * scale;

    // butto via i punti non buoni
    for(int i = 0; i < points.rows; ++i) {
        if(nnDist[(size_t)i] <= threshold)
          cluster.push_back((size_t)i);
    }
    
  }

  //*****************************************************************************/
  //  dbscan
  //*****************************************************************************/
  //
  // maxDistance      Raggio di vicinanza
  // minClusterSize   Numero minimo di punti per formare un cluster
  // clusters         Label di cluster per ciascun punto (>=0: cluster ID, NOISE: -1)
  //
  //*****************************************************************************/
  template <typename T, typename Op = decltype(defaultOp)>
  // [USO] COBBS: trajectoriesCleaner.cpp(2), clustering.cpp(2)
  std::vector<std::size_t> dbscan(const T & data, double maxDistance, int minClusterSize, std::vector<std::vector<std::size_t>> & clusters, Op op = defaultOp) {
        
    const int n = (int)(data.size());
    
    enum { UNVISITED, VISITED };

    std::vector<int> labels(n, -1);
    std::vector<int> state(n, UNVISITED);

    int clusterId = 0;

    auto neighborhoodSize = [&](int idx) {
      int count = 0;
      for(int j=0; j<n; ++j) {
        // [USO] MPL: distance.hpp(6), clustering.hpp  [conteggio cumulativo degli overload]
        if(op(data[idx], data[j]) <= maxDistance) {
          ++count;
          if(count >= minClusterSize)
            return count;
        }
      }
      return count;
    };

    // ciclo su tutti i punti
    for(int i=0; i<n; ++i) {
      
      if(state[i] == VISITED) continue;

      // se il punto ha pochi vicini è NOISE e lo salto
      if(neighborhoodSize(i) < minClusterSize)
        continue;
      
      // aggiungo il punto a seed di partenza
      std::vector<int> seeds = { i };

      // ciclo su tutti i semi
      for(std::size_t k=0; k<seeds.size(); ++k) {
        
        // assegno il seed al cluster
        labels[(size_t)seeds[k]] = clusterId;
        
        // mi segno che l'ho visitato
        state[seeds[k]] = VISITED;
        
        // ciclo su tutti i punti
        for(int j=0; j<n; ++j) {

          // se il punto è già stato visitato lo salto
          if(state[j] == VISITED) continue;
          
          // mi calcolo la distanza
          // [USO] MPL: distance.hpp(6), clustering.hpp  [conteggio cumulativo degli overload]
          if(op(data[seeds[k]], data[j]) <= maxDistance) {
            
            // se è un punto core lo aggiungo all'espanzione
            // [USO] MPL: clustering.hpp
            if(neighborhoodSize(j) >= minClusterSize) {
              seeds.push_back(j);
            } else {
              // se è di bordo lo assegno al cluster e non all'espanzione
              labels[(size_t)j] = clusterId;
            }
            
            // mi segno che l'ho visitato ovvero o è core o bordo
            state[j] = VISITED;
            
          }
          
        } // for j
        
      } // for k

      ++clusterId;
      
    } // for i

    clusters.clear(); clusters.resize((size_t)clusterId);

    std::vector<std::size_t> noise;
    
    // ciclo su tutti i punti
    for(int i=0; i<n; ++i) {
      
      // se hanno un label li metto nel cluster
      if(labels[(size_t)i] >= 0) clusters[(size_t)labels[(size_t)i]].push_back((size_t)i);
      
      // senno bek noise
      else noise.push_back((size_t)i);
      
    }
    
    return noise;
    
  }

} // namespace mpl::clustering


#endif // _H_MPL_CLUSTER_CLUSTERING_H_

